#include "main.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx_ll_iwdg.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

enum { WAIT, READY, PRIME, RAMP, SETTLE, HOLD, COAST, DONE, LOCKED };
enum { SLOW_RPM = (10 * 3591 + 187 / 2) / 187, STEP_RPM = 300, CURRENT_LIMIT = 1000 };
#ifdef MC02_CONTINUOUS_600
enum { STANDALONE = 1, FINAL_RPM = 600, RAMP_MS = 1000 };
#else
enum { STANDALONE = 0, FINAL_RPM = 900, RAMP_MS = 2000 };
#endif
enum { CONTROL_MS = 5, HOLD_MS = 5000, HEARTBEAT_MS = 350 };
enum { START_ONCE = 0x3452554EU, START_CONTINUOUS = 0x34484F4CU, START_900 = 0x3952554EU,
       START_600 = 0x3652554EU, TEST_FIRST = 0x36545331U, TEST_LAST = 0x36545334U,
       TEST_2000_FIRST = 0x32545331U, TEST_2000_LAST = 0x32545334U,
       SINGLE_HOLD_MS = 15000, AVERAGE_MS = 150, GEAR_RATIO = 16 };
static const struct {
    int kp, ki, kd_ms;
} wheel_pid[4] = {
    {5, 54, 0},
    {5, 40, 0},
    {7, 80, 8},
    {6, 64, 0}
};
static const char *const names[] = {
    "WAIT", "READY", "PRIME", "RAMP", "SETTLE", "HOLD", "COAST", "DONE", "LOCKED"
};

volatile uint32_t wheel_request, wheel_heartbeat;
uint32_t wheel_state, c620_status_color = 0x000016U;
int32_t wheel_average_rpm[4];
char c620_report[768];
static struct {
    uint32_t last_ms, total, last_motion, last_angle_change, last_in_band;
    int32_t rpm, current, angle, temp, integral, command;
} motors[4];
static const char *fault = "NONE";
static unsigned fault_id;
static uint32_t zero_acks, drive_acks;
static uint8_t armed, pending, urgent_zero;

typedef struct {
    uint32_t ms;
    int16_t rpm, current, angle, command, temp, average;
} WheelSample;

volatile struct {
    uint32_t ms, state, id;
    int32_t rpm, angle, current, command, temp, average;
    uint32_t count[4];
    WheelSample history[4][256];
} wheel_trip;
int32_t wheel_target_rpm;

static void lock_wheels(FDCAN_HandleTypeDef *can, const char *reason, unsigned id)
{
    if (wheel_state == LOCKED) { return; }
    wheel_trip.ms = HAL_GetTick();
    wheel_trip.state = wheel_state;
    wheel_state = LOCKED;
    wheel_target_rpm = 0;
    fault = reason;
    fault_id = id;
    wheel_trip.id = id;
    if (id >= 1 && id <= 4) {
        wheel_trip.rpm = motors[id-1].rpm;
        wheel_trip.angle = motors[id-1].angle;
        wheel_trip.current = motors[id-1].current;
        wheel_trip.command = motors[id-1].command;
        wheel_trip.temp = motors[id-1].temp;
        wheel_trip.average = wheel_average_rpm[id-1];
    }
    for (unsigned i = 0; i < 4; ++i) {
        motors[i].command = 0;
        motors[i].integral = 0;
    }
    if (can->Instance->TXBRP & FDCAN_TX_BUFFER0) {
        HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0);
    }
    pending = 0;
    urgent_zero = armed;
}

void M3508_Update(FDCAN_HandleTypeDef *can)
{
    static uint32_t last_tick, stable_since, stage_ms, start_ms, sent_ms;
    static uint32_t heartbeat, heartbeat_ms, coast_acks, report_ms, reported_state;
    static uint32_t measure_ms, good_windows, bad_windows[4];
    static int32_t travel[4], filtered_rpm_x4[4], progress[4], control_rpm_x16[4];
    static int32_t control_counts[4], previous_speed[4];
    static unsigned selected;
    static int stage_target = SLOW_RPM, ramp_from, final_rpm = FINAL_RPM;
    static uint8_t initialized, pending_drive, continuous, stepped;
    static const FDCAN_TxHeaderTypeDef tx = {
        .Identifier = 0x200, .IdType = FDCAN_STANDARD_ID, .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8, .FDFormat = FDCAN_CLASSIC_CAN
    };
    uint32_t now = HAL_GetTick();
    if (!initialized) {
        initialized = 1;
        stable_since = now;
        if (RCC->RSR & RCC_RSR_IWDG1RSTF) {
            armed = 1;
            lock_wheels(can, "WATCHDOG", 0);
        }
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
    uint32_t request = wheel_request;
    if (request) { wheel_request = 0; }
    int test_2000 = STANDALONE && request >= TEST_2000_FIRST && request <= TEST_2000_LAST;
    int single_test = test_2000 || (STANDALONE && request >= TEST_FIRST && request <= TEST_LAST);
    int start_request = STANDALONE ? (request == START_600 || single_test) :
        (request == START_ONCE || request == START_CONTINUOUS || request == START_900);
    uint32_t beat = wheel_heartbeat;
    if (beat != heartbeat) {
        heartbeat = beat;
        heartbeat_ms = now;
    }
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET ||
        (request && !start_request)) {
        lock_wheels(can, "STOP", 0);
    }
    if (armed && wheel_state != LOCKED) {
        if (now - last_tick >= 10U) { lock_wheels(can, "LOOP_TIMEOUT", 0); }
        if (!STANDALONE && (!heartbeat || now - heartbeat_ms >= HEARTBEAT_MS)) {
            lock_wheels(can, "LINK_LOST", 0);
        }
        uint32_t deadline = selected ? SINGLE_HOLD_MS + 9000U : (stepped ? 13000U : 11000U);
        if (selected && final_rpm == 2000) { deadline = SINGLE_HOLD_MS + 16000U; }
        if ((!continuous || wheel_state != HOLD) && now - start_ms >= deadline) {
            lock_wheels(can, "DEADLINE", 0);
        }
    }
    uint32_t flags = can->Instance->IR & (FDCAN_IR_RF0L | FDCAN_IR_MRAF | FDCAN_IR_PEA |
        FDCAN_IR_PED | FDCAN_IR_ELO | FDCAN_IR_WDI | FDCAN_IR_BO | FDCAN_IR_EP | FDCAN_IR_EW);
    uint32_t psr = can->Instance->PSR;
    if (flags || (psr & (FDCAN_PSR_BO | FDCAN_PSR_EP | FDCAN_PSR_EW)) ||
        (can->Instance->CCCR & FDCAN_CCCR_INIT)) {
        can->Instance->IR = flags;
        stable_since = now;
        if (armed || wheel_state == READY) { lock_wheels(can, "CAN_ERROR", 0); }
    }
    int speed_limit = stepped && wheel_target_rpm > 150 ? wheel_target_rpm + 150 : 300;
    if (selected && wheel_state == COAST) { speed_limit = final_rpm + 150; }
    int tolerance = stage_target > 500 ? stage_target / 20 : 25;
    for (unsigned n = 0; n < 16 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            lock_wheels(can, "RX_ERROR", 0);
            break;
        }
        if (rx.Identifier == 0x200U) {
            lock_wheels(can, "OTHER_CONTROLLER", 0);
            break;
        }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8 ||
            rx.Identifier < 0x201U || rx.Identifier > 0x204U || data[0] >= 32U) {
            lock_wheels(can, "BAD_FRAME", 0);
            break;
        }
        unsigned i = rx.Identifier - 0x201U;
        if (motors[i].total && now - motors[i].last_ms >= 15U) {
            stable_since = now;
            if (armed) { lock_wheels(can, "RX_GAP", i + 1); }
        }
        int angle = (data[0] << 8) | data[1];
        if (wheel_state >= RAMP && wheel_state <= HOLD) {
            int delta = angle - motors[i].angle;
            if (delta > 4096) { delta -= 8192; }
            if (delta < -4096) { delta += 8192; }
            if (wheel_state != RAMP) { travel[i] += delta; }
            if (STANDALONE && (!selected || selected == i + 1)) {
                control_counts[i] += delta;
                /*累计正向净位移，避免编码器抖动掩盖堵转*/
                progress[i] += delta;
                if (progress[i] >= 256) {
                    motors[i].last_angle_change = now;
                    progress[i] = 0;
                }
            }
        }
        if (!STANDALONE && angle != motors[i].angle) { motors[i].last_angle_change = now; }
        motors[i].angle = angle;
        motors[i].rpm = (int16_t)((data[2] << 8) | data[3]);
        filtered_rpm_x4[i] += motors[i].rpm - filtered_rpm_x4[i] / 4;
        if (STANDALONE) { control_rpm_x16[i] += filtered_rpm_x4[i] - control_rpm_x16[i] / 4; }
        motors[i].current = (int16_t)((data[4] << 8) | data[5]);
        motors[i].temp = data[6];
        motors[i].last_ms = now;
        if (motors[i].total != UINT32_MAX) { ++motors[i].total; }
        /*每轮保留锁定前最后256帧*/
        if (armed && wheel_state != LOCKED) {
            unsigned index = wheel_trip.count[i] & 255U;
            wheel_trip.history[i][index] = (WheelSample){
                now, motors[i].rpm, motors[i].current, angle, motors[i].command,
                motors[i].temp, wheel_average_rpm[i]
            };
            ++wheel_trip.count[i];
        }
        if (motors[i].temp >= 60) { lock_wheels(can, "HOT", i + 1); }
        if (abs(motors[i].current) >= 2400) { lock_wheels(can, "OVERCURRENT", i + 1); }
        if (armed && motors[i].rpm > speed_limit) { lock_wheels(can, "OVERSPEED", i + 1); }
        if (armed && motors[i].rpm < -35) { lock_wheels(can, "REVERSE", i + 1); }
        if (armed && selected && selected != i + 1 && abs(motors[i].rpm) > 20) {
            lock_wheels(can, "INACTIVE_MOVING", i + 1);
        }
        if (abs(motors[i].rpm) > 5 && (wheel_state <= PRIME || wheel_state == COAST)) {
            stable_since = now;
            if (wheel_state == PRIME) { lock_wheels(can, "NOT_STILL", i + 1); }
        }
        int motion_rpm = STANDALONE ? filtered_rpm_x4[i] / 4 : motors[i].rpm;
        if (motion_rpm >= (STANDALONE ? wheel_target_rpm : stage_target) / 4) {
            motors[i].last_motion = now;
        }
        if (abs(motors[i].rpm - stage_target) <= 2 * tolerance) { motors[i].last_in_band = now; }
    }

    unsigned online = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (motors[i].total && now - motors[i].last_ms < 15U) {
            ++online;
        } else {
            stable_since = now;
            if (armed) { lock_wheels(can, "OFFLINE", i + 1); }
        }
        if (wheel_state >= RAMP && wheel_state <= HOLD && (!selected || selected == i + 1)) {
            unsigned stall_ms = stepped && wheel_target_rpm >= STEP_RPM ? 150U : 1600U;
            if (STANDALONE) { stall_ms = wheel_target_rpm >= 150 ? 150U : 1000U; }
            if (now - motors[i].last_motion >= stall_ms ||
                now - motors[i].last_angle_change >= stall_ms) {
                lock_wheels(can, "STALL", i + 1);
            }
            if (wheel_state == HOLD && now - motors[i].last_in_band >= 300U) {
                lock_wheels(can, "TRACKING", i + 1);
            }
        }
    }
    if (pending && !(can->Instance->TXBRP & FDCAN_TX_BUFFER0)) {
        if (can->Instance->TXBTO & FDCAN_TX_BUFFER0) {
            if (pending_drive) { ++drive_acks; }
            else { ++zero_acks; }
        } else if (wheel_state != COAST || !pending_drive) {
            lock_wheels(can, "TX_FAILED", 0);
        }
        pending = 0;
    }
    if (pending && now - sent_ms >= 8U) { lock_wheels(can, "TX_TIMEOUT", 0); }
    if (wheel_state == WAIT || wheel_state == READY) {
        wheel_state = online == 4 && now - stable_since >= 1000U ? READY : WAIT;
    }
    /*脱机版复位后只接受就绪时的新启动指令*/
    if (start_request) {
        if (wheel_state != READY || (!STANDALONE && (!heartbeat || now - heartbeat_ms > 150U))) {
            lock_wheels(can, "START_REJECTED", 0);
        } else {
            __HAL_DBGMCU_UnFreeze_IWDG1();
            LL_IWDG_Enable(IWDG1);
            LL_IWDG_EnableWriteAccess(IWDG1);
            LL_IWDG_SetPrescaler(IWDG1, LL_IWDG_PRESCALER_16);
            LL_IWDG_SetReloadCounter(IWDG1, 199U);
            armed = 1;
            selected = single_test ? request - (test_2000 ? TEST_2000_FIRST : TEST_FIRST) + 1U : 0U;
            final_rpm = test_2000 ? 2000 : FINAL_RPM;
            continuous = request != START_ONCE && !single_test;
            stepped = request == START_900 || STANDALONE;
            stage_target = stepped ? STEP_RPM : SLOW_RPM;
            start_ms = stage_ms = now;
            wheel_state = PRIME;
            urgent_zero = 1;
        }
    }
    if (wheel_state == PRIME && now - stage_ms >= 500U) {
        if (zero_acks < 75U || !LL_IWDG_IsReady(IWDG1) || IWDG1->RLR != 199U ||
            IWDG1->PR != LL_IWDG_PRESCALER_16) {
            lock_wheels(can, "PRECHECK", 0);
        } else {
            for (unsigned i = 0; i < 4; ++i) {
                motors[i].last_motion = motors[i].last_angle_change = now;
            }
            wheel_state = RAMP;
            stage_ms = now;
        }
    }
    if (wheel_state == RAMP && now - stage_ms >= RAMP_MS) {
        wheel_state = SETTLE;
        stage_ms = measure_ms = now;
    }
    if (wheel_state == RAMP) {
        wheel_target_rpm = ramp_from + (stage_target - ramp_from) * (int)(now - stage_ms) / RAMP_MS;
    } else if (wheel_state == SETTLE || wheel_state == HOLD) {
        wheel_target_rpm = stage_target;
    } else {
        wheel_target_rpm = 0;
    }
    /*连续两个窗口核对四轮编码器实际位移*/
    if ((wheel_state == SETTLE || wheel_state == HOLD) && now - measure_ms >= AVERAGE_MS) {
        unsigned at_speed = 0;
        for (unsigned i = 0; i < 4; ++i) {
            wheel_average_rpm[i] = (int32_t)((int64_t)travel[i] * 60000 /
                (8192 * (int32_t)(now - measure_ms)));
            travel[i] = 0;
            if (selected && selected != i + 1) { continue; }
            int error = abs(wheel_average_rpm[i] - stage_target);
            if (error <= tolerance) { ++at_speed; }
            if (wheel_state == HOLD) {
                bad_windows[i] = error > 2 * tolerance ? bad_windows[i] + 1U : 0U;
                if (bad_windows[i] >= 2U) { lock_wheels(can, "ENCODER_SPEED", i + 1); }
            }
        }
        measure_ms = now;
        good_windows = at_speed == (selected ? 1U : 4U) ? good_windows + 1U : 0U;
    }
    if (wheel_state == SETTLE) {
        if (now - stage_ms >= 2000U) { lock_wheels(can, "NOT_AT_SPEED", 0); }
        else if (good_windows >= 2U) {
            if (stepped && stage_target < final_rpm) {
                ramp_from = stage_target;
                stage_target += STEP_RPM;
                if (stage_target > final_rpm) { stage_target = final_rpm; }
                good_windows = 0;
                wheel_state = RAMP;
            } else {
                wheel_state = HOLD;
            }
            stage_ms = now;
        }
    }
    if (wheel_state == HOLD && !continuous && now - stage_ms >= (selected ? SINGLE_HOLD_MS : HOLD_MS)) {
        wheel_state = COAST;
        wheel_target_rpm = 0;
        stage_ms = stable_since = now;
        coast_acks = zero_acks;
        urgent_zero = 1;
        if (pending && HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0) != HAL_OK) {
            lock_wheels(can, "CANCEL_ERROR", 0);
        }
    }
    if (wheel_state == COAST && now - stable_since >= 250U && zero_acks - coast_acks >= 40U) {
        wheel_state = DONE;
        armed = 0;
    }

    uint32_t dt = now - sent_ms;
    if (armed && !pending && !(can->Instance->TXBRP & FDCAN_TX_BUFFER0) &&
        (urgent_zero || dt >= CONTROL_MS)) {
        uint8_t payload[8] = {0};
        pending_drive = 0;
        for (unsigned i = 0; i < 4; ++i) {
            int command = 0;
            if (wheel_state >= RAMP && wheel_state <= HOLD && (!selected || selected == i + 1)) {
                /*控制使用平滑反馈，保护仍检查每帧原始转速*/
                int speed = stepped ? filtered_rpm_x4[i] / 4 : motors[i].rpm;
                int rise_limit = motors[i].command + 20;
                int correction, integral_delta;
                if (STANDALONE) {
                    speed = control_rpm_x16[i] / 16;
                    int error = wheel_target_rpm - speed;
                    int damping = dt ? wheel_pid[i].kd_ms * (speed - previous_speed[i]) / (int)dt : 0;
                    previous_speed[i] = speed;
                    int kp = wheel_pid[i].kp;
                    if (wheel_target_rpm < 150) { kp = 3 + (kp - 3) * wheel_target_rpm / 150; }
                    correction = kp * error - damping;
                    /*积分使用编码器实际位移，限流时抑制积分累积*/
                    int distance_error = wheel_target_rpm * (int)dt - (int)((int64_t)control_counts[i] * 60000 / 8192);
                    control_counts[i] = 0;
                    integral_delta = wheel_pid[i].ki * distance_error;
                    if (speed >= 300) { rise_limit = motors[i].command + 60; }
                    int demand = correction + motors[i].integral / 1000;
                    if (integral_delta > 0 && (demand >= CURRENT_LIMIT || (error > 55 && demand >= rise_limit))) {
                        integral_delta = 0;
                    }
                } else {
                    int error = wheel_target_rpm - speed;
                    correction = (stepped ? 2 : 4) * error;
                    integral_delta = error < 0 || motors[i].command < CURRENT_LIMIT ? 6 * error * (int)dt : 0;
                }
                motors[i].integral += integral_delta;
                if (motors[i].integral < 0) { motors[i].integral = 0; }
                if (motors[i].integral > CURRENT_LIMIT * 1000) { motors[i].integral = CURRENT_LIMIT * 1000; }
                command = correction + motors[i].integral / 1000;
                if (command > rise_limit) { command = rise_limit; }
                if (command > CURRENT_LIMIT) { command = CURRENT_LIMIT; }
                if (command < 0) { command = 0; }
            }
            motors[i].command = command;
            if (command) { pending_drive = 1; }
            payload[2*i] = (uint8_t)(command >> 8);
            payload[2*i+1] = (uint8_t)command;
        }
        sent_ms = now;
        urgent_zero = 0;
        if (HAL_FDCAN_AddMessageToTxBuffer(can, &tx, payload, FDCAN_TX_BUFFER0) != HAL_OK ||
            HAL_FDCAN_EnableTxBufferRequest(can, FDCAN_TX_BUFFER0) != HAL_OK) {
            lock_wheels(can, "TX_ERROR", 0);
        } else {
            pending = 1;
        }
    }
    if (now != last_tick && LL_IWDG_IsReady(IWDG1)) {
        LL_IWDG_ReloadCounter(IWDG1);
    }
    last_tick = now;

    if (now - report_ms < 250U && reported_state == wheel_state) { return; }
    report_ms = now;
    reported_state = wheel_state;
    c620_status_color = wheel_state == LOCKED ? 0x200000U :
        wheel_state == DONE ? 0x001818U : wheel_state == READY ? 0x000F00U :
        wheel_state == WAIT ? 0x000016U : 0x1C0A00U;
    uint32_t ecr = can->Instance->ECR;
    int len = snprintf(c620_report, sizeof(c620_report),
        "CAN1 FOUR ms=%lu state=%s fault=%s id=%u online=%u/4 REC=%lu TEC=%lu "
        "drive_acks=%lu zero_acks=%lu continuous=%u target_rpm=%ld%s",
        (unsigned long)now, names[wheel_state], fault, fault_id, online,
        (unsigned long)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos),
        (unsigned long)(ecr & FDCAN_ECR_TEC), (unsigned long)drive_acks, (unsigned long)zero_acks,
        (unsigned)continuous, (long)wheel_target_rpm, STANDALONE ? "" : "\r\n");
    if (len < 0 || (size_t)len >= sizeof(c620_report)) { return; }
    if (STANDALONE) {
        int n = snprintf(c620_report + len, sizeof(c620_report) - len,
            " selected=%u shaft_target_rpm=%ld.%02ld\r\n", selected, (long)wheel_target_rpm / GEAR_RATIO,
            (long)wheel_target_rpm % GEAR_RATIO * 100 / GEAR_RATIO);
        if (n < 0 || (size_t)n >= sizeof(c620_report) - len) { return; }
        len += n;
    }
    if (wheel_state == LOCKED) {
        int n = snprintf(c620_report + len, sizeof(c620_report) - len,
            "TRIP ms=%lu stage=%s id=%u rpm=%ld angle=%ld current_raw=%ld cmd_before=%ld temp_C=%ld avg_rpm=%ld\r\n",
            (unsigned long)wheel_trip.ms, names[wheel_trip.state], fault_id,
            (long)wheel_trip.rpm, (long)wheel_trip.angle, (long)wheel_trip.current,
            (long)wheel_trip.command, (long)wheel_trip.temp, (long)wheel_trip.average);
        if (n < 0 || (size_t)n >= sizeof(c620_report) - len) { return; }
        len += n;
    }
    for (unsigned i = 0; i < 4; ++i) {
        int n = snprintf(c620_report + len, sizeof(c620_report) - len,
            "0x%03X count=%lu age_ms=%ld angle=%ld rpm=%ld current_raw=%ld temp_C=%ld cmd=%ld avg_rpm=%ld\r\n",
            0x201U + i, (unsigned long)motors[i].total,
            motors[i].total ? (long)(now - motors[i].last_ms) : -1L,
            (long)motors[i].angle, (long)motors[i].rpm, (long)motors[i].current,
            (long)motors[i].temp, (long)motors[i].command,
            (long)(wheel_state == SETTLE || wheel_state == HOLD ? wheel_average_rpm[i] : 0));
        if (n < 0 || (size_t)n >= sizeof(c620_report) - len) { return; }
        len += n;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState) {
        memcpy(UserTxBufferHS, c620_report, len);
        CDC_Transmit_HS(UserTxBufferHS, (uint16_t)len);
    }
    __set_PRIMASK(mask);
}
