#include "main.h"
#include "autotune_bridge.h"
#include "chassis_led.h"
#include "dm_motor.h"
#include "ext_imu.h"
#include "feeder_ctrl.h"
#include "friction_ctrl.h"
#include "gimbal_ctrl.h"
#include "radar_comm.h"
#include "rc_dbus.h"
#include "robot_mode.h"
#include "stm32h7xx_ll_iwdg.h"
#include "vision_comm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan2;

enum { WAIT = 0, READY = 1, RC_DRIVE = 6, AUTOTUNE = 8 };
enum {
    CONTROL_MS       = 2,
    COUNTS           = 8192,
    CMD_MAX          = 12000,
    WHEEL_TIMEOUT_MS = 150,
    WHEEL_HOT_C      = 95,
    WHEEL_RESUME_C   = 85
};

/* 用转子实测行程和偏航传动比将 13 kg 整车质量与等效转动惯量折算为四轮电流前馈 */
#define ROTOR_RAD_PER_RPM (3.14159265f / 30.0f)
#define ROTOR_NM_PER_RAW  (0.30f * 187.0f / 3591.0f * 20.0f / 16384.0f)
#define GEAR_RATIO        15.76f
#define K_LIN_MPS         (0.1076053f * ROTOR_RAD_PER_RPM / GEAR_RATIO)
#define K_YAW_RADPS       (ROTOR_RAD_PER_RPM / 50.99f)
#define CHASSIS_MASS_KG   13.0f
#define CHASSIS_IZ_KGM2   0.70f
#define KA_LIN_FF         (CHASSIS_MASS_KG * K_LIN_MPS * K_LIN_MPS / (4.0f * ROTOR_NM_PER_RAW * ROTOR_RAD_PER_RPM))
#define KA_ROT_FF         (CHASSIS_IZ_KGM2 * K_YAW_RADPS * K_YAW_RADPS / (4.0f * ROTOR_NM_PER_RAW * ROTOR_RAD_PER_RPM))

static const float ACCEL_FF_TAU_S      = 0.032f;
static const float ACCEL_FF_GAIN       = 0.68f;
static const float DEG2RAD             = 0.0174532925f;
static const float NORMAL_TRANS_RATIO  = 3640.0f / 2600.0f;
/* 小陀螺起转/停转角加速度限幅：将整车起转力矩控制在全向轮附着极限内，抑制打滑甩云台 */
static const float SPINTOP_ACCEL_RADS2 = 12.0f;
static const float SPINTOP_DECEL_RADS2 = 15.0f;

volatile struct {
    int32_t enable;
    int32_t strafe_enable;
    float   ka_lin;
    float   ka_rot;
    float   stick_expo;
} rc_cfg = {
    .enable        = 1,
    .strafe_enable = 1,
    .ka_lin        = KA_LIN_FF,
    .ka_rot        = KA_ROT_FF,
    .stick_expo    = 0.30f
};

static const char *const kStateNames[] = {
    [WAIT] = "WAIT", [READY] = "READY", [RC_DRIVE] = "RC_DRIVE", [AUTOTUNE] = "AUTOTUNE"
};

uint32_t chassis_state;
uint32_t c620_status_color = 0U;
char     c620_report[1536];
volatile robot_mode_t g_robot_mode = ROBOT_MODE_SAFE;

static chassis_led_t chassis_led;

_Static_assert((unsigned)CHASSIS_LED_STATE_WAIT == (unsigned)WAIT &&
               (unsigned)CHASSIS_LED_STATE_READY == (unsigned)READY &&
               (unsigned)CHASSIS_LED_STATE_RC_DRIVE == (unsigned)RC_DRIVE &&
               (unsigned)CHASSIS_LED_STATE_AUTOTUNE == (unsigned)AUTOTUNE,
               "chassis_led state enum mismatch");
_Static_assert((unsigned)CHASSIS_LED_MODE_SAFE == (unsigned)ROBOT_MODE_SAFE &&
               (unsigned)CHASSIS_LED_MODE_NORMAL == (unsigned)ROBOT_MODE_NORMAL &&
               (unsigned)CHASSIS_LED_MODE_SPINTOP == (unsigned)ROBOT_MODE_SPINTOP &&
               (unsigned)CHASSIS_LED_MODE_RADAR_DRIVE == (unsigned)ROBOT_MODE_RADAR_DRIVE &&
               (unsigned)CHASSIS_LED_MODE_NORMAL_TRACK == (unsigned)ROBOT_MODE_NORMAL_TRACK &&
               (unsigned)CHASSIS_LED_MODE_TRACK_FIRE == (unsigned)ROBOT_MODE_TRACK_FIRE &&
               (unsigned)CHASSIS_LED_MODE_MANUAL_FEED == (unsigned)ROBOT_MODE_MANUAL_FEED,
               "chassis_led mode enum mismatch");
_Static_assert((unsigned)CHASSIS_LED_CRUISE_OFF == (unsigned)CRUISE_OFF &&
               (unsigned)CHASSIS_LED_CRUISE_TRACKING == (unsigned)CRUISE_TRACKING &&
               (unsigned)CHASSIS_LED_CRUISE_HOLD == (unsigned)CRUISE_HOLD &&
               (unsigned)CHASSIS_LED_CRUISE_SWEEP == (unsigned)CRUISE_SWEEP,
               "chassis_led cruise enum mismatch");

UART_HandleTypeDef huart10;
DMA_HandleTypeDef  hdma_uart10_tx;

static const char *fault = "NONE";
static unsigned    fault_id;
static uint32_t    fault_ms;
static int         fault_rpm, fault_cmd;
static uint32_t    zero_acks, drive_acks;
static uint8_t     rc_safe_seen;

/* 底盘单环轮速 PID 与世界系惯量前馈状态（已合并冗余软件 MIT 项） */
static float wheel_int[4], prev_notch_rpm[4], d_rpm_lpf[4];
static float prev_vx_w, prev_vy_w, prev_wz;
static float acc_vx_w, acc_vy_w, acc_wz;
static float hold_heading_rad, heading_err_deg, heading_corr_rpm;
static float speed_scale = 1.0f;
static float spin_omega_ref;
static uint8_t prev_spin_active;
static autotune_cmd_out_t at_cmd;

static struct {
    uint32_t last_ms;
    uint8_t  online, hot;
    int      angle, rpm, current, temp, cmd, position;
    int      window_counts, average, target;
    float    rpm_lpf, notch_z1, notch_z2, notch_rpm;
} wheel[4];

/* 调试探针只读的云台反馈快照（保持 gimbal_log 符号供 tools/identify_gimbal.py 采集） */
typedef struct {
    uint32_t ms;
    float    yaw_world_rads, yaw_motor_rads, yaw_torque_nm;
    float    pitch_rad, pitch_rads, pitch_torque_nm, pitch_world_rads;
} GimbalSample;

#define GIMBAL_LOG_CAPACITY 128U
static volatile struct {
    uint32_t     magic, count;
    GimbalSample samples[GIMBAL_LOG_CAPACITY];
} gimbal_log;

#ifdef MC02_GIMBAL_CALIBRATION
enum { CAL_IDLE, CAL_WAIT, CAL_LEVEL, CAL_RUN, CAL_DONE, CAL_ABORT };
_Static_assert((unsigned)CAL_IDLE + 1U == (unsigned)CHASSIS_LED_CAL_IDLE &&
               (unsigned)CAL_WAIT + 1U == (unsigned)CHASSIS_LED_CAL_WAIT &&
               (unsigned)CAL_LEVEL + 1U == (unsigned)CHASSIS_LED_CAL_LEVEL &&
               (unsigned)CAL_RUN + 1U == (unsigned)CHASSIS_LED_CAL_RUN &&
               (unsigned)CAL_DONE + 1U == (unsigned)CHASSIS_LED_CAL_DONE &&
               (unsigned)CAL_ABORT + 1U == (unsigned)CHASSIS_LED_CAL_ABORT,
               "chassis_led calibration enum mismatch");
static volatile struct {
    uint32_t magic, heartbeat, state, error, now_ms, start_ms, count, status;
    float    pitch_deg, yaw_deg, pitch_speed, yaw_speed, pitch_torque, yaw_torque;
    float    pitch_target, yaw_target;
} calibration;
#ifdef MC02_HI91_CALIBRATION
#define CAL_MAGIC 0x48493931U
#define CAL_KEY   0xCA91U
enum { HI91_POINT_SAMPLES = 100, HI91_POINTS = 18 };
typedef struct {
    uint32_t ms, imu_samples, point;
    float    yaw_rad, pitch_rad, gyro[3], quat[4];
} Hi91Sample;
_Static_assert(sizeof(Hi91Sample) == 48U, "HI91 sample size");
static volatile Hi91Sample calibration_data[HI91_POINTS * HI91_POINT_SAMPLES]
    __attribute__((section(".gimbal_capture"), aligned(32)));
/* 偏航相对起点，俯仰相对标定中心，编号零只定位不采集 */
static const struct { int8_t yaw, pitch, point; } hi91_path[] = {
    {0, -10, 0},
    {-24, -10, 1}, {-24, 0, 2}, {-24, 8, 3},
    {0, 8, 4}, {0, 0, 5}, {0, -10, 6},
    {24, -10, 7}, {24, 0, 8}, {24, 8, 9},
    {24, 0, 0},
    {24, 8, 10}, {24, 0, 11}, {24, -10, 12},
    {0, -10, 13}, {0, 0, 14}, {0, 8, 15},
    {-24, 8, 16}, {-24, 0, 17}, {-24, -10, 18},
    {0, -10, 0}, {0, -17, 0}
};
#else
#define CAL_MAGIC 0x47434131U
#define CAL_KEY   0xCA13U
static volatile GimbalSample calibration_data[8000]
    __attribute__((section(".gimbal_capture"), aligned(32)));
#endif
float calibration_pitch_deg, calibration_pitch_rads;
float calibration_yaw_deg, calibration_yaw_rads;
#endif

static float wrap_rad_f(float a)
{
    while (a > 3.14159265f)  { a -= 6.28318530f; }
    while (a < -3.14159265f) { a += 6.28318530f; }
    return a;
}

static float clampf_sym(float v, float lim)
{
    if (v > lim)  { return lim; }
    if (v < -lim) { return -lim; }
    return v;
}

#ifdef MC02_GIMBAL_CALIBRATION
static float wrap_deg_f(float a)
{
    while (a > 180.0f)  { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}
#endif

static uint8_t chassis_init_subsystems(uint32_t *out_rc_retry_ms)
{
    Gimbal_Init();
    Feeder_Init();
    gimbal_log.magic = 0x474D4201U;
#ifdef MC02_GIMBAL_CALIBRATION
    calibration.magic = CAL_MAGIC;
#endif
    Friction_Init();
    Autotune_Init();
    Vision_Init();
    Radar_Init();

    uint8_t boot_wdg_reset = 0U;
    if (RCC->RSR & RCC_RSR_IWDG1RSTF) {
        fault          = "WATCHDOG";
        fault_ms       = HAL_GetTick();
        boot_wdg_reset = 1U;
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();

    uint8_t rc_ready = rc_dbus_init();
    *out_rc_retry_ms = HAL_GetTick();
    if (!rc_ready) {
        fault    = "UART_INIT";
        fault_ms = *out_rc_retry_ms;
    }

    ext_imu_init();

    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_USART10_CLK_ENABLE();

    GPIO_InitTypeDef pins = {
        .Pin       = GPIO_PIN_3,
        .Mode      = GPIO_MODE_AF_PP,
        .Pull      = GPIO_PULLUP,
        .Speed     = GPIO_SPEED_FREQ_VERY_HIGH,
        .Alternate = GPIO_AF11_USART10
    };
    HAL_GPIO_Init(GPIOE, &pins);

    huart10.Instance            = USART10;
    huart10.Init.BaudRate       = UART10_TELEMETRY_BAUD;
    huart10.Init.WordLength     = UART_WORDLENGTH_8B;
    huart10.Init.StopBits       = UART_STOPBITS_1;
    huart10.Init.Parity         = UART_PARITY_NONE;
    huart10.Init.Mode           = UART_MODE_TX;
    huart10.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
    huart10.Init.OverSampling   = UART_OVERSAMPLING_16;
    huart10.Init.ClockPrescaler = UART_PRESCALER_DIV1;

    hdma_uart10_tx.Instance                 = DMA1_Stream1;
    hdma_uart10_tx.Init.Request             = DMA_REQUEST_USART10_TX;
    hdma_uart10_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_uart10_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_uart10_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_uart10_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart10_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_uart10_tx.Init.Mode                = DMA_NORMAL;
    hdma_uart10_tx.Init.Priority            = DMA_PRIORITY_LOW;
    hdma_uart10_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    if (HAL_UART_Init(&huart10) == HAL_OK && HAL_DMA_Init(&hdma_uart10_tx) == HAL_OK) {
        __HAL_LINKDMA(&huart10, hdmatx, hdma_uart10_tx);
        HAL_NVIC_SetPriority(USART10_IRQn, 7U, 0U);
        HAL_NVIC_EnableIRQ(USART10_IRQn);
        HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 7U, 0U);
        HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    }

#ifdef DEBUG
    __HAL_DBGMCU_FREEZE_IWDG1();
#endif
    LL_IWDG_Enable(IWDG1);
    LL_IWDG_EnableWriteAccess(IWDG1);
    LL_IWDG_SetPrescaler(IWDG1, LL_IWDG_PRESCALER_32);
    LL_IWDG_SetReloadCounter(IWDG1, 499U); /* ~500 ms */

    ChassisLed_Init(&chassis_led, HAL_GetTick(), boot_wdg_reset);

    return rc_ready;
}

static void poll_can1_rx(FDCAN_HandleTypeDef *can,
                         uint32_t now,
                         int bus_off,
                         int was_active,
                         uint32_t *stable_ms)
{
    Gimbal_CheckYawTimeout(now, bus_off);

    if (can->Instance->IR & FDCAN_IR_RF1L) {
        can->Instance->IR = FDCAN_IR_RF1L;
        ++g_v4_details.bus[0].lost;
    }

    for (unsigned n = 0; n < 16U && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO1); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO1, &rx, data) != HAL_OK) {
            ++g_v4_details.bus[0].rx_errors;
            break;
        }
        ++g_v4_details.bus[0].rx_count;
        if (bus_off) { continue; }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8) {
            ++g_v4_details.bus[0].rx_errors;
            continue;
        }
        if (rx.Identifier == FEEDER_CAN_RX_ID) {
            Feeder_OnCanRx(data, now);
        } else if (rx.Identifier == YAW_MST_ID) {
            (void)Gimbal_OnYawCanRx(data, now);
        } else {
            ++g_v4_details.bus[0].rx_errors;
        }
    }

    for (unsigned n = 0; n < 16U && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            ++g_v4_details.bus[0].rx_errors;
            break;
        }
        ++g_v4_details.bus[0].rx_count;
        if (bus_off) { continue; }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8 ||
            rx.Identifier < 0x201U || rx.Identifier > 0x204U || data[0] >= 32U) {
            ++g_v4_details.bus[0].rx_errors;
            continue;
        }
        unsigned i = rx.Identifier - 0x201U;
        ++g_v4_details.drive.wheel_rx[i];
        int angle = ((int)data[0] << 8) | data[1];
        int delta = angle - wheel[i].angle;
        if (delta > 4096)  { delta -= COUNTS; }
        if (delta < -4096) { delta += COUNTS; }
        int rpm = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);
        if (!wheel[i].online || (now - wheel[i].last_ms) >= WHEEL_TIMEOUT_MS) {
            delta = 0;
            wheel[i].rpm_lpf  = (float)rpm;
            wheel[i].notch_z1 = 0.0f;
            wheel[i].notch_z2 = 0.0f;
        }
        wheel[i].online   = 1U;
        wheel[i].angle    = angle;
        wheel[i].rpm      = rpm;
        wheel[i].rpm_lpf += 0.25f * ((float)rpm - wheel[i].rpm_lpf);
        /* 1 kHz 34 Hz Q=2.5 窄带陷波抑制行星齿轮箱扭振共振，保留中频高相位裕度 */
        {
            float x = wheel[i].rpm_lpf;
            float y = 0.9593233f * x + wheel[i].notch_z1;
            wheel[i].notch_z1 = -1.8750322f * (x - y) + wheel[i].notch_z2;
            wheel[i].notch_z2 = 0.9593233f * x - 0.9186467f * y;
            wheel[i].notch_rpm = y;
        }
        wheel[i].current = (int16_t)(((uint16_t)data[4] << 8U) | data[5]);
        wheel[i].temp    = data[6];
        wheel[i].last_ms = now;
        if (wheel[i].temp >= WHEEL_HOT_C)       { wheel[i].hot = 1U; }
        else if (wheel[i].temp <= WHEEL_RESUME_C) { wheel[i].hot = 0U; }
        if (abs(rpm) > 5) { *stable_ms = now; }
        if (was_active) {
            wheel[i].position       = (int32_t)((uint32_t)wheel[i].position + (uint32_t)delta);
            wheel[i].window_counts += delta;
        }
    }
}

#ifdef MC02_GIMBAL_CALIBRATION
static robot_mode_t step_calibration_mode(uint32_t now,
                                          const rc_dbus_state_t *rc,
                                          int estop,
                                          robot_mode_t rmode,
                                          unsigned online,
                                          unsigned hot_id,
                                          int ready,
                                          int was_active,
                                          int yaw_ok)
{
    static uint32_t last_key, link_ms, wait_ms;
    static float    pitch_start, yaw_start;
    const dm_motor_t *ym = (const dm_motor_t *)&g_gimbal_diag.yaw_motor;
    const dm_motor_t *pm = (const dm_motor_t *)&g_gimbal_diag.pitch_motor;

    uint32_t key = calibration.heartbeat;
    int fresh = key != last_key && (key >> 16) == CAL_KEY;
    if (fresh) { link_ms = now; }
    last_key = key;

    int safe = rc->switch_position[RC_DBUS_SW_RIGHT_INDEX] == RC_DBUS_SW_UP;
    int centered = 1, still = (online == 4U);
    for (unsigned i = 0; i < 4U; ++i) {
        if (abs(rc->channel[i]) > RC_DBUS_DEADBAND) { centered = 0; }
        if (abs(wheel[i].rpm) > 50) { still = 0; }
    }
    float pitch = g_gimbal_diag.pitch_enc_deg;
    const float pitch_center = PITCH_CAL_CENTER_DEG;
#ifdef MC02_HI91_CALIBRATION
    static uint32_t step, move_ms, settled_ms;
    float heading = g_gimbal_diag.yaw_rel_deg;
#else
    float heading = ext_imu_state.yaw_deg;
#endif
    uint32_t err = 0;
    if (estop || !rc->online || (now - rc->last_frame_ms) > 60U || !centered ||
        rc->switch_position[RC_DBUS_SW_LEFT_INDEX] != RC_DBUS_SW_UP) {
        err = 1;
    } else if (!still || hot_id) {
        err = 2;
    } else if (!ext_imu_state.online || (now - ext_imu_state.last_sample_ms) > 8U ||
               !isfinite(heading) || !isfinite(ext_imu_state.yaw_rate_dps)) {
        err = 3;
    } else if (!yaw_ok || !pm->online || pm->checked != DM_REG_COUNT ||
               pm->motor_state > 1U || !isfinite(pitch)) {
        err = 4;
    } else if ((FLASH->OPTSR2_CUR & FLASH_OPTSR2_TCM_AXI_SHARED) > 1U ||
               (SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        err = 5;
    } else if (pitch < pitch_center - 25.8f || pitch > pitch_center + 10.5f ||
               fabsf(ym->speed) > 3.3f || fabsf(pm->speed) > 2.6f ||
               fabsf(ym->torque) > 2.0f || fabsf(pm->torque) > 1.9f) {
        err = 6;
    }

    if (calibration.state == CAL_IDLE) {
        if (!safe || !rc_safe_seen || ym->motor_state || pm->motor_state ||
            fabsf(ym->speed) > 0.1f || fabsf(pm->speed) > 0.1f) {
            err = 7;
        }
        if (fresh && !err) {
            wait_ms           = now;
            calibration.state = CAL_WAIT;
        }
    }

    if (calibration.state >= CAL_WAIT && calibration.state <= CAL_RUN) {
        if ((key >> 16) != CAL_KEY || (now - link_ms) > 250U) { err = 8; }
        if (calibration.state == CAL_WAIT) {
            if ((now - wait_ms) > 90000U || !rc_safe_seen || !ready || was_active ||
                ym->motor_state || pm->motor_state) {
                err = 9;
            }
            if (!safe) {
                if (rmode != ROBOT_MODE_NORMAL || (now - wait_ms) < 500U ||
                    fabsf(ym->speed) > 0.1f || fabsf(pm->speed) > 0.1f) {
                    err = 10;
                }
                if (!err) {
                    calibration.start_ms = now;
                    pitch_start          = pitch;
                    yaw_start            = heading;
#ifdef MC02_HI91_CALIBRATION
                    step       = 0U;
                    move_ms    = now;
                    settled_ms = now;
#endif
                    calibration.state = CAL_LEVEL;
                }
            }
        }
        uint32_t elapsed = now - calibration.start_ms;
        if (calibration.state == CAL_LEVEL || calibration.state == CAL_RUN) {
            if (rmode != ROBOT_MODE_NORMAL || (elapsed > 0U && chassis_state != RC_DRIVE)) { err = 11; }
            if (elapsed > 100U && (ym->phase != DM_PHASE_RUNNING ||
                pm->phase != DM_PHASE_RUNNING || (now - pm->status_ms) > 8U ||
                (now - ym->status_ms) > 8U)) {
                err = 12;
            }
#ifdef MC02_HI91_CALIBRATION
            const uint32_t steps = sizeof(hi91_path) / sizeof(hi91_path[0]);
            uint32_t point       = hi91_path[step].point;
            uint32_t first       = point ? (point - 1U) * HI91_POINT_SAMPLES : 0U;
            float from_yaw       = step ? (float)hi91_path[step - 1U].yaw : 0.0f;
            float from_pitch     = step ? pitch_center + (float)hi91_path[step - 1U].pitch : pitch_start;
            float dy             = (float)hi91_path[step].yaw - from_yaw;
            float dp             = pitch_center + (float)hi91_path[step].pitch - from_pitch;
            uint32_t duration    = (!step || dy != 0.0f) ? 2000U : 1250U;
            uint32_t t           = now - move_ms;
            float u              = fminf((float)t / (float)duration, 1.0f);
            float k              = u * u * u * (10.0f + u * (6.0f * u - 15.0f));
            float slope          = 30000.0f * u * u * (1.0f - u) * (1.0f - u) * DEG2RAD / (float)duration;
            calibration_yaw_deg    = wrap_deg_f(yaw_start + from_yaw + k * dy);
            calibration_pitch_deg  = from_pitch + k * dp;
            calibration_yaw_rads   = slope * dy;
            calibration_pitch_rads = slope * dp;
            float yaw_error        = err ? 0.0f : fabsf(wrap_deg_f(heading - calibration_yaw_deg));
            float pitch_error      = fabsf(pitch - calibration_pitch_deg);
            if (!err && elapsed > 100U && (ym->motor_state != 1U || pm->motor_state != 1U)) { err = 12; }
            if (!err && (fabsf(wrap_deg_f(heading - yaw_start)) > 25.0f ||
                (step && step + 1U < steps && pitch < pitch_center - 11.0f))) { err = 13; }
            if (!err && (yaw_error > 6.0f || pitch < calibration_pitch_deg - 4.0f ||
                pitch > fmaxf(calibration_pitch_deg, g_gimbal_cfg.pitch_min_deg) + 4.0f)) { err = 15; }
            if (!err && t > duration + 6000U) { err = 16; }
            float gyro2 = 0.0f, q2 = 0.0f;
            for (unsigned i = 0; i < 3U; ++i) { gyro2 += ext_imu_state.gyro_dps[i] * ext_imu_state.gyro_dps[i]; }
            for (unsigned i = 0; i < 4U; ++i) { q2 += ext_imu_state.quat[i] * ext_imu_state.quat[i]; }
            if (!err && (!(q2 > 0.91f && q2 < 1.09f) || !isfinite(gyro2))) { err = 3; }
            int steady = t >= duration && yaw_error < 0.45f && pitch_error < 0.45f &&
                         fabsf(ym->speed) < 0.055f && fabsf(pm->speed) < 0.055f && gyro2 < 9.0f;
            uint32_t n = calibration.count;
            if (point && (n < first || n >= first + HI91_POINT_SAMPLES)) { err = 17; }
            if (!err && (!steady || (point && n > first && (now - calibration_data[n - 1U].ms) > 60U))) {
                settled_ms = now;
                if (point) { calibration.count = first; }
            } else if (!err && (now - settled_ms) >= 350U) {
                if (point && (now - ym->status_ms) <= 2U && (now - pm->status_ms) <= 2U &&
                    (now - ext_imu_state.last_sample_ms) <= 2U &&
                    (n == first || ((now - calibration_data[n - 1U].ms) >= 20U &&
                                    ext_imu_state.sample_count != calibration_data[n - 1U].imu_samples))) {
                    volatile Hi91Sample *sample = &calibration_data[n];
                    sample->ms          = now;
                    sample->imu_samples = ext_imu_state.sample_count;
                    sample->point       = point;
                    sample->yaw_rad     = heading * DEG2RAD;
                    sample->pitch_rad   = pitch * DEG2RAD;
                    for (unsigned i = 0; i < 3U; ++i) { sample->gyro[i] = ext_imu_state.gyro_dps[i]; }
                    for (unsigned i = 0; i < 4U; ++i) { sample->quat[i] = ext_imu_state.quat[i]; }
                    __DMB();
                    calibration.count = ++n;
                }
                if (!point || n == first + HI91_POINT_SAMPLES) {
                    if (++step == steps) {
                        if (n == HI91_POINTS * HI91_POINT_SAMPLES) { calibration.state = CAL_DONE; }
                        else { err = 17; }
                    } else {
                        move_ms = settled_ms = now;
                        calibration.state    = CAL_RUN;
                    }
                }
            }
#else
            if (fabsf(wrap_deg_f(heading - yaw_start)) > 25.0f ||
                (elapsed > 1400U && elapsed < 35500U && pitch < pitch_center - 11.0f)) { err = 13; }
            if (elapsed >= 2000U && calibration.state == CAL_LEVEL) {
                if (fabsf(pitch - pitch_center) > 2.0f || fabsf(pm->speed) > 0.15f ||
                    fabsf(ym->speed) > 0.15f) { err = 14; }
                if (!err) { calibration.state = CAL_RUN; }
            }
            calibration_yaw_deg    = yaw_start;
            calibration_pitch_deg  = pitch_center;
            calibration_yaw_rads   = 0.0f;
            calibration_pitch_rads = 0.0f;
            if (elapsed < 1400U) {
                float phase = 3.14159265f * (float)elapsed / 1400.0f;
                float delta = pitch_start - pitch_center;
                calibration_pitch_deg  += 0.5f * delta * (1.0f + cosf(phase));
                calibration_pitch_rads  = -0.5f * delta * DEG2RAD * 3.14159265f / 1.4f * sinf(phase);
            } else if ((elapsed >= 2000U && elapsed < 18000U) ||
                       (elapsed >= 19000U && elapsed < 35000U)) {
                int yaw_axis    = elapsed >= 19000U;
                uint32_t ms     = elapsed - (yaw_axis ? 19000U : 2000U);
                uint32_t band   = (ms / 4000U) % 2U;
                uint32_t t      = ms % 4000U;
                float amplitude = yaw_axis ? (band ? 19.0f : 16.0f) : 7.0f;
                if (ms >= 8000U) { amplitude = -amplitude; }
                float hz    = yaw_axis ? (band ? 0.75f : 0.5f) : (band ? 1.75f : 1.0f);
                float omega = 6.28318530f * hz;
                float phase = omega * (float)t * 0.001f;
                float edge  = 3.14159265f * fminf((float)(t < 2000U ? t : 4000U - t) / 800.0f, 1.0f);
                float gain  = 0.5f * (1.0f - cosf(edge));
                float slope = (t < 2000U ? 1.0f : -1.0f) * (3.14159265f / 1.6f) * sinf(edge);
                float angle = amplitude * gain * sinf(phase);
                float speed = amplitude * DEG2RAD * (gain * omega * cosf(phase) + slope * sinf(phase));
                if (yaw_axis) {
                    calibration_yaw_deg  += angle;
                    calibration_yaw_rads  = speed;
                } else {
                    calibration_pitch_deg  += angle;
                    calibration_pitch_rads  = speed;
                }
            } else if (elapsed >= 35500U) {
                float phase = 3.14159265f * fminf((float)(elapsed - 35500U) / 1800.0f, 1.0f);
                calibration_pitch_deg  -= 8.5f * (1.0f - cosf(phase));
                calibration_pitch_rads  = -8.5f * DEG2RAD * 3.14159265f / 1.8f * sinf(phase);
            }
            if (fabsf(pitch - calibration_pitch_deg) > 4.0f ||
                fabsf(wrap_deg_f(heading - calibration_yaw_deg)) > 6.0f) { err = 15; }
            if (elapsed >= 38000U) { calibration.state = CAL_DONE; }
#endif
        }
        if (err) { calibration.state = CAL_ABORT; }
    }

    if (calibration.state != CAL_LEVEL && calibration.state != CAL_RUN) { rmode = ROBOT_MODE_SAFE; }
    if (calibration.state != CAL_DONE && (calibration.state != CAL_ABORT || calibration.error == 0U)) {
        calibration.error = err;
    }
    calibration.now_ms = now;
    calibration.status = rc->switch_position[RC_DBUS_SW_RIGHT_INDEX] |
                         ((uint32_t)rc->switch_position[RC_DBUS_SW_LEFT_INDEX] << 8) |
                         ((uint32_t)ym->motor_state << 16) | ((uint32_t)pm->motor_state << 24);
    calibration.pitch_deg    = pitch;
    calibration.yaw_deg      = heading;
    calibration.pitch_speed  = g_gimbal_cfg.pitch_motor_sign * pm->speed;
    calibration.yaw_speed    = ym->speed;
    calibration.pitch_torque = g_gimbal_cfg.pitch_motor_sign * pm->torque;
    calibration.yaw_torque   = ym->torque;
    calibration.pitch_target = calibration_pitch_deg;
    calibration.yaw_target   = calibration_yaw_deg;
    return rmode;
}
#endif

static void step_chassis_control(FDCAN_HandleTypeDef *can,
                                 uint32_t now,
                                 uint32_t *sent_ms,
                                 int bus_off,
                                 int active,
                                 int transition,
                                 unsigned online,
                                 robot_mode_t rmode,
                                 const rc_dbus_state_t *rc,
                                 float ch_heading_rad,
                                 float yaw_rel_rad,
                                 float omega_ch_kin)
{
    static const FDCAN_TxHeaderTypeDef tx = {
        .Identifier  = 0x200U,
        .IdType      = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength  = FDCAN_DLC_BYTES_8,
        .FDFormat    = FDCAN_CLASSIC_CAN
    };

    if (bus_off) {
        return;
    }
    uint32_t dt = now - *sent_ms;
    if (can->Instance->TXBRP & FDCAN_TX_BUFFER0) {
        if (dt >= 10U) {
            HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0);
            ++g_v4_details.bus[0].tx_errors;
        }
        return;
    }
    if (!active) {
        if (!transition && (online == 0U || dt < 20U)) {
            return;
        }
    } else if (!transition && dt < CONTROL_MS) {
        return;
    }

    uint8_t payload[8] = {0};
    float dt_s = (float)(dt > 10U ? CONTROL_MS : dt) * 0.001f;
    /* 解耦底盘与 Yaw/zero_now：有轮在线即可驱动，单轮掉线仅撤该轮电流 */
    int drive_control = active && (online > 0U);
#ifdef MC02_GIMBAL_CALIBRATION
    drive_control = 0;
#endif
    g_v4_details.system.control_dt_ms = feedback_age_ms(now, *sent_ms, *sent_ms != 0U);
    g_v4_details.system.drive_active  = (uint8_t)drive_control;
    g_v4_details.system.heading_lock  = 0U;
    speed_scale = 1.0f;

    if (drive_control) {
        const autotune_params_t *p = &g_autotune_params;
        float fwd_req = 0.0f, right_req = 0.0f, rot_req = 0.0f;
        /* 使用无延迟的四轮正运动学角速度，彻底消除云台甩头导致的 HI91 时延假尖峰 */
        float omega_ch = omega_ch_kin;
        heading_err_deg  = 0.0f;
        heading_corr_rpm = 0.0f;

        int is_spintop = 0, is_radar_spin = 0, is_braking = 0;
        float cmd_vx_w = 0.0f, cmd_vy_w = 0.0f, cmd_wz = 0.0f;
        float radar_spin_rads = 0.0f;

        if (chassis_state == AUTOTUNE) {
            is_spintop = at_cmd.spintop;
            is_braking = at_cmd.braking;
            cmd_vx_w   = at_cmd.vx_world_rpm;
            cmd_vy_w   = at_cmd.vy_world_rpm;
            cmd_wz     = at_cmd.wz_rpm;
        } else if (robot_mode_is_manual_chassis(rmode)) {
            int16_t raw_f = rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_FORWARD]);
            int16_t raw_r = rc_cfg.strafe_enable ? rc_dbus_apply_deadband(rc->channel[RC_DBUS_CH_RIGHT]) : 0;
            float fwd_norm   = (float)raw_f / (float)RC_DBUS_STICK_SPAN;
            float right_norm = (float)raw_r / (float)RC_DBUS_STICK_SPAN;
            float lin_mag    = hypotf(fwd_norm, right_norm);
            if (lin_mag > 1.0f) {
                fwd_norm   /= lin_mag;
                right_norm /= lin_mag;
                lin_mag     = 1.0f;
            }
            float expo = clampf_sym(rc_cfg.stick_expo, 0.8f);
            if (expo < 0.0f) { expo = 0.0f; }
            if (lin_mag > 1e-4f && expo > 0.0f) {
                float gain = ((1.0f - expo) * lin_mag + expo * lin_mag * lin_mag) / lin_mag;
                fwd_norm   *= gain;
                right_norm *= gain;
            }
            is_spintop = robot_mode_is_spintop(rmode) ? 1 : 0;
            /* 普通挡按 max_translate_rpm 同比例缩放（默认 2600*1.4=3640），调低限速时真正生效 */
            float max_lin = is_spintop
                ? p->max_translate_rpm
                : fminf(p->max_wheel_rpm, p->max_translate_rpm * NORMAL_TRANS_RATIO);
            cmd_vx_w   = fwd_norm * max_lin;
            cmd_vy_w   = right_norm * max_lin;
            is_braking = (!is_spintop && fabsf(cmd_vx_w) < 1.0f && fabsf(cmd_vy_w) < 1.0f) ? 1 : 0;
        } else if (robot_mode_is_radar(rmode)) {
            if (Radar_IsMotionActive()) {
                cmd_vx_w = clampf_sym(g_radar_state.vx_gimbal_mps / K_LIN_MPS, p->max_wheel_rpm);
                cmd_vy_w = clampf_sym(-g_radar_state.vy_gimbal_mps / K_LIN_MPS, p->max_wheel_rpm);
                if (g_radar_state.indep_spin) {
                    is_radar_spin   = 1;
                    radar_spin_rads = g_radar_state.chassis_rate_rads;
                    is_braking      = 0;
                } else {
                    is_braking = (fabsf(cmd_vx_w) < 1.0f && fabsf(cmd_vy_w) < 1.0f) ? 1 : 0;
                }
            } else {
                is_braking = 1;
            }
        } else {
            is_braking = 1;
        }

        float angle_ff = yaw_rel_rad;
        float vx_w_cmd = 0.0f, vy_w_cmd = 0.0f;
        int spin_req       = is_radar_spin || is_spintop;
        int allow_spindown = (chassis_state != AUTOTUNE) &&
                             (!robot_mode_is_radar(rmode) || Radar_IsMotionActive());
        int is_spindown    = (!spin_req && allow_spindown && fabsf(spin_omega_ref) > 0.15f);
        float omega_lead   = g_gimbal_diag.yaw_world_rate_valid
            ? g_gimbal_diag.yaw_chassis_omega_lpf : omega_ch;

        if (spin_req) {
            float spin_target = is_radar_spin ? radar_spin_rads : p->spintop_target_rads;
            if (!prev_spin_active && fabsf(spin_omega_ref) <= 0.15f) {
                /* 无冲击切入：从当前底盘自转角速度平滑起坡 */
                spin_omega_ref = is_spintop
                    ? fmaxf(0.0f, fminf(omega_ch, spin_target))
                    : clampf_sym(omega_ch, fabsf(spin_target) + 1.0f);
            }
            float step = SPINTOP_ACCEL_RADS2 * dt_s;
            float diff = spin_target - spin_omega_ref;
            if (diff > step)       { spin_omega_ref += step; }
            else if (diff < -step) { spin_omega_ref -= step; }
            else                   { spin_omega_ref  = spin_target; }
            prev_spin_active = 1U;

            float spin_err = spin_omega_ref - omega_ch;
            rot_req  = (spin_omega_ref / K_YAW_RADPS) + clampf_sym(380.0f * spin_err, 1400.0f);
            if (is_spintop && rot_req < 0.0f) { rot_req = 0.0f; }
            angle_ff = yaw_rel_rad - p->spintop_lead_s * omega_lead;
            vx_w_cmd = cmd_vx_w;
            vy_w_cmd = cmd_vy_w;
            hold_heading_rad = ch_heading_rad;
        } else if (is_spindown) {
            /* 退出小陀螺（仍在运行态）时平滑降速，避免满流反刹打滑冲击云台 */
            float step = SPINTOP_DECEL_RADS2 * dt_s;
            if (spin_omega_ref > step)       { spin_omega_ref -= step; }
            else if (spin_omega_ref < -step) { spin_omega_ref += step; }
            else                             { spin_omega_ref  = 0.0f; }
            prev_spin_active = 0U;
            is_braking       = 0;

            float spin_err = spin_omega_ref - omega_ch;
            rot_req  = (spin_omega_ref / K_YAW_RADPS) + clampf_sym(380.0f * spin_err, 1400.0f);
            angle_ff = yaw_rel_rad - p->spintop_lead_s * omega_lead;
            vx_w_cmd = cmd_vx_w;
            vy_w_cmd = cmd_vy_w;
            hold_heading_rad = ch_heading_rad;
        } else {
            spin_omega_ref   = 0.0f;
            prev_spin_active = 0U;
            if (!is_braking) {
                vx_w_cmd = cmd_vx_w;
                vy_w_cmd = cmd_vy_w;
                if (fabsf(cmd_wz) < 1.0f) {
                    float psi_err = wrap_rad_f(ch_heading_rad - hold_heading_rad);
                    g_v4_details.system.heading_lock = 1U;
                    heading_err_deg  = psi_err / DEG2RAD;
                    heading_corr_rpm = clampf_sym(-(p->heading_kp * psi_err + p->heading_kd * omega_ch), 1800.0f);
                    rot_req          = heading_corr_rpm;
                } else {
                    hold_heading_rad = ch_heading_rad;
                    rot_req          = cmd_wz;
                }
            } else {
                hold_heading_rad = ch_heading_rad;
            }
        }

        float c_ff = cosf(angle_ff), s_ff = sinf(angle_ff);
        fwd_req   = c_ff * vx_w_cmd + s_ff * vy_w_cmd;
        right_req = c_ff * vy_w_cmd - s_ff * vx_w_cmd;

        float max_w    = p->max_wheel_rpm;
        rot_req        = clampf_sym(rot_req, max_w * 0.72f);
        float headroom = max_w - fabsf(rot_req);
        float peak     = fabsf(fwd_req) + fabsf(right_req);
        if (peak > headroom && peak > 1.0f) {
            float sc  = headroom / peak;
            speed_scale = sc;
            fwd_req   *= sc;
            right_req *= sc;
            vx_w_cmd  *= sc;
            vy_w_cmd  *= sc;
        }

        /* 世界系惯性加速度微分 -> 13 kg 整车质量前馈 + 0.70 kg*m^2 转动惯量前馈 */
        float inv_dt_ff = 1.0f / (ACCEL_FF_TAU_S + dt_s);
        acc_vx_w  = (ACCEL_FF_TAU_S * acc_vx_w + (vx_w_cmd - prev_vx_w)) * inv_dt_ff;
        acc_vy_w  = (ACCEL_FF_TAU_S * acc_vy_w + (vy_w_cmd - prev_vy_w)) * inv_dt_ff;
        acc_wz    = (ACCEL_FF_TAU_S * acc_wz   + (rot_req  - prev_wz))   * inv_dt_ff;
        prev_vx_w = vx_w_cmd;
        prev_vy_w = vy_w_cmd;
        prev_wz   = rot_req;

        float lin_dot  = vx_w_cmd * acc_vx_w + vy_w_cmd * acc_vy_w;
        float lin_lim  = (lin_dot < 0.0f || is_braking) ? 5200.0f : 4500.0f;
        float rot_lim  = (rot_req * acc_wz < 0.0f || is_braking) ? 10000.0f : 8500.0f;
        float acc_mag  = hypotf(acc_vx_w, acc_vy_w);
        float acc_sc   = (acc_mag > lin_lim && acc_mag > 1.0f) ? (lin_lim / acc_mag) : 1.0f;
        float ax_w_c   = acc_vx_w * acc_sc;
        float ay_w_c   = acc_vy_w * acc_sc;
        float ff_mass_f = ACCEL_FF_GAIN * rc_cfg.ka_lin * (c_ff * ax_w_c + s_ff * ay_w_c);
        float ff_mass_r = ACCEL_FF_GAIN * rc_cfg.ka_lin * (c_ff * ay_w_c - s_ff * ax_w_c);
        float ff_mass_y = ACCEL_FF_GAIN * rc_cfg.ka_rot * clampf_sym(acc_wz, rot_lim);

        g_v4_details.drive.forward_rpm = fwd_req;
        g_v4_details.drive.right_rpm   = right_req;
        g_v4_details.drive.turn_rpm    = rot_req;
        g_v4_details.drive.ff_forward  = ff_mass_f;
        g_v4_details.drive.ff_right    = ff_mass_r;
        g_v4_details.drive.ff_turn     = ff_mass_y;

        /* 单轮清晰速度 PID + 摩擦前馈 + 质量惯量前馈（单轮掉线仅清该轮，≥95℃ 单轮降流 50%） */
        for (unsigned i = 0; i < 4U; ++i) {
            if (!wheel[i].online) {
                wheel[i].cmd    = 0;
                wheel[i].target = 0;
                wheel_int[i]    = 0.0f;
                continue;
            }
            float f = (i == 0U || i == 3U) ? 1.0f : -1.0f;
            float r = (i < 2U) ? -1.0f : 1.0f;
            float tgt_rpm = f * fwd_req + r * right_req + rot_req;
            wheel[i].target = (int)roundf(tgt_rpm);

            if (is_braking && fabsf(wheel[i].notch_rpm) < 40.0f) {
                wheel_int[i] = 0.0f;
            }
            float err_rpm   = tgt_rpm - wheel[i].notch_rpm;
            float raw_d_rpm = (wheel[i].notch_rpm - prev_notch_rpm[i]) / dt_s;
            prev_notch_rpm[i] = wheel[i].notch_rpm;
            d_rpm_lpf[i] += (raw_d_rpm - d_rpm_lpf[i]) * (dt_s / (0.012f + dt_s));

            float i_fric_ff = (fabsf(tgt_rpm) > 20.0f)
                ? (p->wheel_ff_current * clampf_sym(tgt_rpm / 120.0f, 1.0f))
                : 0.0f;
            float i_mass_ff = (is_braking && fabsf(wheel[i].notch_rpm) < 40.0f)
                ? 0.0f
                : (f * ff_mass_f + r * ff_mass_r + ff_mass_y);

            float pd   = p->wheel_kp * err_rpm - p->wheel_kd * d_rpm_lpf[i] + i_fric_ff + i_mass_ff;
            float imax = wheel[i].hot ? (p->wheel_max_current * 0.5f) : p->wheel_max_current;
            if (fabsf(pd + wheel_int[i]) < imax || err_rpm * wheel_int[i] < 0.0f) {
                wheel_int[i] = clampf_sym(wheel_int[i] + p->wheel_ki * err_rpm * dt_s, imax * 0.65f);
            }
            int prev_cmd = wheel[i].cmd;
            int cmd      = (int)roundf(clampf_sym(pd + wheel_int[i], imax));
            int diff_cmd = cmd - prev_cmd;
            if (diff_cmd > 1100)  { cmd = prev_cmd + 1100; }
            if (diff_cmd < -1100) { cmd = prev_cmd - 1100; }
            if (cmd > CMD_MAX)    { cmd = CMD_MAX; }
            if (cmd < -CMD_MAX)   { cmd = -CMD_MAX; }
            wheel[i].cmd = cmd;
        }
    } else {
        spin_omega_ref   = 0.0f;
        prev_spin_active = 0U;
        g_v4_details.drive.forward_rpm = 0.0f;
        g_v4_details.drive.right_rpm   = 0.0f;
        g_v4_details.drive.turn_rpm    = 0.0f;
        g_v4_details.drive.ff_forward  = 0.0f;
        g_v4_details.drive.ff_right    = 0.0f;
        g_v4_details.drive.ff_turn     = 0.0f;
        for (unsigned i = 0; i < 4U; ++i) {
            wheel[i].cmd    = 0;
            wheel[i].target = 0;
        }
    }

    int any_drive = 0;
    for (unsigned i = 0; i < 4U; ++i) {
        int cmd = wheel[i].cmd;
        if (cmd) { any_drive = 1; }
        payload[2U * i]      = (uint8_t)((uint16_t)(int16_t)cmd >> 8U);
        payload[2U * i + 1U] = (uint8_t)(int16_t)cmd;
    }
    *sent_ms = now;
    if (HAL_FDCAN_AddMessageToTxBuffer(can, &tx, payload, FDCAN_TX_BUFFER0) != HAL_OK ||
        HAL_FDCAN_EnableTxBufferRequest(can, FDCAN_TX_BUFFER0) != HAL_OK) {
        ++g_v4_details.bus[0].tx_errors;
    } else {
        ++g_v4_details.bus[0].tx_count;
        ++g_v4_details.system.chassis_count;
        if (any_drive) { ++drive_acks; }
        else           { ++zero_acks; }
    }
}

static void record_gimbal_log(uint32_t now,
                              unsigned online,
                              robot_mode_t rmode,
                              int attitude_ok,
                              float yaw_rate_rads)
{
    static uint32_t sample_ms;
    if ((now - sample_ms) < 5U) { return; }
    sample_ms = now;

    int stationary = (online == 4U);
    for (unsigned i = 0; i < 4U; ++i) {
        if (abs(wheel[i].rpm) > 50) { stationary = 0; }
    }
    const dm_motor_t *ym = (const dm_motor_t *)&g_gimbal_diag.yaw_motor;
    const dm_motor_t *pm = (const dm_motor_t *)&g_gimbal_diag.pitch_motor;
    if (stationary && chassis_state == RC_DRIVE && rmode == ROBOT_MODE_NORMAL &&
        ym->phase == DM_PHASE_RUNNING && (now - ym->status_ms) <= 2U &&
        attitude_ok && (now - ext_imu_state.last_sample_ms) <= 2U &&
        pm->phase == DM_PHASE_RUNNING && (now - pm->status_ms) <= 2U) {
        uint32_t n = gimbal_log.count;
        volatile GimbalSample *s = &gimbal_log.samples[n % GIMBAL_LOG_CAPACITY];
        s->ms               = now;
        s->yaw_world_rads   = yaw_rate_rads;
        s->yaw_motor_rads   = ym->speed;
        s->yaw_torque_nm    = ym->torque;
        s->pitch_rad        = g_gimbal_diag.pitch_enc_deg * DEG2RAD;
        s->pitch_rads       = g_gimbal_cfg.pitch_motor_sign * pm->speed;
        s->pitch_torque_nm  = g_gimbal_cfg.pitch_motor_sign * pm->torque;
        s->pitch_world_rads = ext_imu_state.pitch_rate_dps * DEG2RAD;
#if defined(MC02_GIMBAL_CALIBRATION) && !defined(MC02_HI91_CALIBRATION)
        if (calibration.state == CAL_RUN && (now - calibration.start_ms) < 35000U &&
            calibration.count < sizeof(calibration_data) / sizeof(calibration_data[0])) {
            calibration_data[calibration.count] = *s;
            __DMB();
            ++calibration.count;
        }
#endif
        __DMB();
        gimbal_log.count = n + 1U;
    }
}

static void send_v4_telemetry(uint32_t now,
                              const rc_dbus_state_t *rc,
                              robot_mode_t rmode,
                              int active,
                              int attitude_ok,
                              int yaw_ok,
                              float ch_fwd_mps,
                              float ch_right_mps,
                              float ch_heading_rad,
                              float yaw_rel_rad,
                              float omega_ch_kin,
                              float a_imu_f,
                              float a_imu_r)
{
    if (!huart10.hdmatx || !Autotune_IsV4Due(&huart10, now)) { return; }

    const dm_motor_t *ym = (const dm_motor_t *)&g_gimbal_diag.yaw_motor;
    autotune_telemetry_in_t v4_in;
    memset(&v4_in, 0, sizeof(v4_in));
    v4_in.now_ms = now;

    for (unsigned i = 0; i < 4U; ++i) {
        v4_in.wheel_target_rotor_rpm[i] = (float)wheel[i].target;
        v4_in.wheel_actual_rotor_rpm[i] = (int16_t)wheel[i].rpm;
        v4_in.wheel_cmd_current[i]      = (int16_t)wheel[i].cmd;
        v4_in.wheel_torque_current[i]   = (int16_t)wheel[i].current;
        v4_in.wheel_angle[i]            = (uint16_t)wheel[i].angle;
        v4_in.wheel_temp[i]             = (uint8_t)wheel[i].temp;
        v4_in.wheel_online[i]           = wheel[i].online;
        g_v4_details.wheels[i].position  = wheel[i].position;
        g_v4_details.wheels[i].notch_rpm = wheel[i].notch_rpm;
        g_v4_details.wheels[i].average   = (int16_t)wheel[i].average;
        g_v4_details.wheels[i].age_ms    = feedback_age_ms(now, wheel[i].last_ms,
                                                           g_v4_details.drive.wheel_rx[i] != 0U);
    }

    v4_in.imu_online = (uint8_t)(ext_imu_state.online ? 1U : 0U);
    v4_in.imu_cal    = (uint8_t)attitude_ok;
    /* 正常整车版 V4 主帧统一上报已旋转的云台坐标三轴，使 gz 与 yaw_rate_dps 极性一致 */
    for (unsigned j = 0; j < 3U; ++j) {
#ifdef MC02_HI91_CALIBRATION
        v4_in.imu_gyro_dps[j]   = ext_imu_state.gyro_dps[j];
        v4_in.imu_accel_mps2[j] = ext_imu_state.accel_mps2[j];
#else
        v4_in.imu_gyro_dps[j]   = ext_imu_state.gimbal_gyro_dps[j];
        v4_in.imu_accel_mps2[j] = ext_imu_state.gimbal_acc_g[j] * 9.80665f;
#endif
    }
    v4_in.imu_yaw_deg      = ext_imu_state.yaw_deg;
    v4_in.imu_yaw_rate_dps = ext_imu_state.yaw_rate_dps;
    v4_in.imu_temp         = ext_imu_state.temperature_c;
    v4_in.imu_samples      = ext_imu_state.sample_count;
    v4_in.imu_errors       = ext_imu_state.error_count;

    v4_in.yaw_online      = (uint8_t)(yaw_ok ? 1U : 0U);
    v4_in.yaw_enabled     = (uint8_t)(ym->phase == DM_PHASE_RUNNING ? 1U : 0U);
    v4_in.yaw_motor_state = ym->motor_state;
    v4_in.yaw_rel_rad     = yaw_rel_rad;
    v4_in.yaw_vel_rads    = ym->speed;
    v4_in.yaw_torque_nm   = ym->torque;
    v4_in.yaw_target_rad  = (chassis_state == AUTOTUNE)
        ? at_cmd.target_world_yaw_rad
        : (g_gimbal_diag.yaw_world_hold_deg * DEG2RAD);
    v4_in.yaw_world_rad   = ext_imu_state.yaw_deg * DEG2RAD;
    v4_in.chassis_state   = (uint8_t)chassis_state;
    v4_in.mode_full       = (uint8_t)rmode;
    v4_in.yaw_phase       = ym->phase;
    v4_in.yaw_status_seen = ym->ever_seen;
    v4_in.yaw_status_ms   = ym->status_ms;
    v4_in.yaw_ref_rads    = g_gimbal_diag.yaw_ref_rads;
    v4_in.yaw_cmd_nm      = g_gimbal_diag.yaw_torque_cmd;
    v4_in.yaw_world_ref   = g_gimbal_diag.yaw_world_ref_rads;
    v4_in.speed_scale     = speed_scale;
    v4_in.yaw_mos_temp    = ym->mos_temp;
    v4_in.yaw_coil_temp   = ym->coil_temp;
    v4_in.yaw_fault_mask  = (!ym->status_seen ? 1U : 0U) |
                            (ym->motor_state > 1U ? 2U : 0U) |
                            (ym->angle_good < DM_READY_FRAMES ? 4U : 0U) |
                            (ym->checked < DM_REG_COUNT ? 8U : 0U) |
                            (ym->phase == DM_PHASE_RUNNING && (now - ym->control_ms) > 8U ? 16U : 0U) |
                            (fabsf(ym->torque) > 6.5f ? 32U : 0U);
    v4_in.chassis_fault   = fault;
    v4_in.yaw_stop        = g_gimbal_diag.yaw_last_stop;
    v4_in.feed_fault      = g_feeder.fault;

    g_v4_details.drive.hold_rad      = hold_heading_rad;
    g_v4_details.drive.chassis_rate  = omega_ch_kin;
    g_v4_details.yaw.angle_age_ms    = feedback_age_ms(now, ym->status_ms, g_gimbal_diag.yaw_angle_frames != 0U);
    g_v4_details.yaw.angle_frames    = g_gimbal_diag.yaw_angle_frames;
    g_v4_details.yaw.bad_frames      = ym->bad_frames;
    g_v4_details.yaw.enables         = ym->enables;
    g_v4_details.yaw.controls        = ym->controls;
    g_v4_details.yaw.tx_errors       = ym->tx_errors;
    g_v4_details.yaw.stop_ms         = g_gimbal_diag.yaw_stop_ms;
    g_v4_details.yaw.hold_deg        = g_gimbal_diag.yaw_hold_deg;
    g_v4_details.yaw.chassis_lpf     = g_gimbal_diag.yaw_chassis_omega_lpf;
    g_v4_details.yaw.tmax            = ym->tmax;
    g_v4_details.yaw.timeout_ticks   = (uint16_t)ym->timeout_ticks;
    g_v4_details.yaw.checked         = ym->checked;
    g_v4_details.yaw.timeout_write   = ym->timeout_write;

    g_v4_details.feeder.frames       = g_feeder.frames;
    g_v4_details.feeder.bad          = g_feeder.bad;
    g_v4_details.feeder.conflicts    = g_feeder.conflicts;
    g_v4_details.feeder.unload_ms    = g_feeder.unload_ms;
    g_v4_details.feeder.position     = g_feeder.position;
    g_v4_details.feeder.rpm          = (int16_t)g_feeder.rpm;
    g_v4_details.feeder.cmd          = (int16_t)g_feeder.cmd;
    g_v4_details.feeder.current      = (int16_t)g_feeder.current;
    g_v4_details.feeder.target       = (int16_t)g_feeder.target;
    g_v4_details.feeder.peak_cmd     = (int16_t)g_feeder.peak_cmd;
    g_v4_details.feeder.unload_rpm   = (int16_t)g_feeder.unload_rpm;
    g_v4_details.feeder.age_ms       = feedback_age_ms(now, g_feeder.last_ms, g_feeder.frames != 0U);
    g_v4_details.feeder.angle        = (uint16_t)g_feeder.angle;
    g_v4_details.feeder.filtered     = g_feeder.filtered;
    g_v4_details.feeder.integral     = g_feeder.integral;
    g_v4_details.feeder.ready        = g_feeder.ready;
    g_v4_details.feeder.pending      = g_feeder.pending;
    g_v4_details.feeder.starting     = g_feeder.starting;
    g_v4_details.feeder.braking      = (uint8_t)(g_feeder.braking || (g_feeder.recovery && g_feeder.cmd > 0));

    g_v4_details.system.drive_acks   = drive_acks;
    g_v4_details.system.zero_acks    = zero_acks;
    g_v4_details.system.fault_ms     = fault_ms;
    g_v4_details.system.fault_rpm    = (int16_t)fault_rpm;
    g_v4_details.system.fault_cmd    = (int16_t)fault_cmd;
    g_v4_details.system.trial_target = (int16_t)g_v4_details.drive.forward_rpm;
    g_v4_details.system.fault_id     = (uint8_t)fault_id;
    g_v4_details.system.armed        = (uint8_t)active;
    g_v4_details.system.pending      = 0U;
    g_v4_details.system.zero_now     = 0U;
    g_v4_details.system.rc_session   = (uint8_t)(chassis_state == RC_DRIVE);
    g_v4_details.system.rc_safe_seen = rc_safe_seen;
    g_v4_details.system.rc_enabled   = (uint8_t)rc_cfg.enable;
#ifdef MC02_GIMBAL_CALIBRATION
    g_v4_details.system.calibration  = (uint8_t)(calibration.state + 1U);
#endif
    g_v4_details.nav.imu_forward        = a_imu_f;
    g_v4_details.nav.imu_right          = a_imu_r;
    g_v4_details.nav.yaw_integral       = g_gimbal_diag.yaw_integral;
    g_v4_details.nav.yaw_world_integral = g_gimbal_diag.yaw_world_integral;
    g_v4_details.nav.world_rate_valid   = g_gimbal_diag.yaw_world_rate_valid;

    g_v4_details.mechanism.feed_tail        = g_feeder.tail;
    g_v4_details.mechanism.feed_online      = (uint8_t)(g_feeder.frames && (now - g_feeder.last_ms) < FEEDER_TIMEOUT_MS);
    g_v4_details.mechanism.feed_goal        = g_feeder.goal;
    g_v4_details.mechanism.feed_unstable_ms = g_feeder.unstable_ms;

    v4_in.rc                     = *rc;
    v4_in.forward_mps            = ch_fwd_mps;
    v4_in.right_mps              = ch_right_mps;
    v4_in.chassis_heading_rad    = ch_heading_rad;
    v4_in.heading_error_deg      = heading_err_deg;
    v4_in.heading_correction_rpm = heading_corr_rpm;
    if (chassis_state == AUTOTUNE) {
        v4_in.robot_mode_code = at_cmd.spintop ? 2U : 1U;
    } else if (chassis_state == RC_DRIVE) {
        v4_in.robot_mode_code = robot_mode_is_spintop(rmode) ? 2U : 1U;
    } else {
        v4_in.robot_mode_code = 0U;
    }
    v4_in.world_pitch_rad  = ext_imu_state.pitch_up_deg * DEG2RAD;
    v4_in.enc_pitch_rad    = g_gimbal_diag.pitch_enc_deg * DEG2RAD;
    v4_in.target_pitch_rad = g_gimbal_diag.pitch_target_deg * DEG2RAD;
    v4_in.world_roll_rad   = ext_imu_state.roll_deg * DEG2RAD;
    v4_in.pitch_cmd        = (int16_t)roundf(g_gimbal_diag.pitch_torque_cmd * 1000.0f);
    v4_in.vis_yaw          = g_vision_state.target_yaw_rad;
    v4_in.vis_pitch        = g_vision_state.target_pitch_proto_rad;
    v4_in.vis_dist         = g_vision_state.distance_m;
    v4_in.vis_rx           = g_vision_state.rx_frames;
    v4_in.vis_tx           = g_vision_state.tx_frames;
    v4_in.vis_crc          = g_vision_state.rx_crc_errors;
    v4_in.vis_on           = g_vision_state.online;
    v4_in.vis_trk          = g_vision_state.tracking;
    v4_in.vis_act          = (uint8_t)(robot_mode_is_track(rmode) && Vision_IsTrackingActive());

    Autotune_MaybeSendV4(&huart10, &v4_in);
}

/* 仅在状态跃迁或故障刷新时更新 SWD 文本报告，避免 10 Hz 大型 snprintf 污染 1 kHz 控制周期 */
static void update_swd_report_on_event(uint32_t now,
                                       unsigned online,
                                       const rc_dbus_state_t *rc,
                                       robot_mode_t rmode,
                                       int attitude_ok,
                                       int yaw_ok)
{
    const dm_motor_t *ym = (const dm_motor_t *)&g_gimbal_diag.yaw_motor;
    snprintf(c620_report, sizeof(c620_report),
        "ms=%lu state=%s fault=%s id=%u online=%u drive=%lu zero=%lu att=%u mode=%s safe=%u\r\n"
        "yaw ok=%u ph=%u st=%u chk=%u rel_md=%ld stop=%s | pit on=%u ph=%u st=%u enc_md=%ld\r\n"
        "feed flt=%s rec=%u ret=%u rpm=%d | fric flt=%s rdy=%u | rad flt=%04X mode=%u | led=%s/%s\r\n",
        (unsigned long)now, kStateNames[chassis_state], fault, fault_id, online,
        (unsigned long)drive_acks, (unsigned long)zero_acks, (unsigned)attitude_ok,
        robot_mode_name(rmode), (unsigned)rc_safe_seen,
        (unsigned)yaw_ok, (unsigned)ym->phase, ym->status_seen ? (unsigned)ym->motor_state : 255U,
        (unsigned)ym->checked, (long)roundf(g_gimbal_diag.yaw_rel_deg * 1000.0f), g_gimbal_diag.yaw_last_stop,
        (unsigned)g_gimbal_diag.pitch_online, (unsigned)g_gimbal_diag.pitch_phase,
        (unsigned)g_gimbal_diag.pitch_motor_state, (long)roundf(g_gimbal_diag.pitch_enc_deg * 1000.0f),
        g_feeder.fault, (unsigned)g_feeder.recovery, (unsigned)g_feeder.retries, g_feeder.rpm,
        g_friction_diag.fault ? g_friction_diag.fault : "NONE", (unsigned)g_friction_diag.ready_to_fire,
        (unsigned)g_radar_state.faults, (unsigned)g_radar_state.active_mode,
        ChassisLed_CodeName(ChassisLed_GetCode(&chassis_led)),
        ChassisLed_AlertName(ChassisLed_GetAlert(&chassis_led)));
    (void)rc;
}

void M3508_Update(FDCAN_HandleTypeDef *can)
{
    static uint8_t  initialized, rc_ready, led_updated;
    static uint32_t last_tick, stable_ms, sent_ms, measure_ms, odom_ms, rc_retry_ms;
    static uint32_t last_led_ms, last_report_state = 0xFFFFFFFFU, last_report_fault_ms;
    static uint32_t last_report_led_code = 0xFFFFFFFFU, last_report_led_alert = 0xFFFFFFFFU;
    static const char *last_report_feed_fault;

    if (!initialized) {
        initialized = 1U;
        rc_ready    = chassis_init_subsystems(&rc_retry_ms);
        last_tick = stable_ms = odom_ms = HAL_GetTick();
    }

    ext_imu_update();
    if (!rc_ready && (HAL_GetTick() - rc_retry_ms) >= 1000U) {
        rc_ready    = rc_dbus_init();
        rc_retry_ms = HAL_GetTick();
    }

    rc_dbus_state_t rc = {0};
    if (rc_ready) { rc_dbus_sample(&rc); }

    uint32_t now       = HAL_GetTick();
    robot_mode_t rmode = robot_mode_decode(&rc);
    int attitude_ok    = ext_imu_state.online && ext_imu_state.attitude_valid;
#ifdef MC02_HI91_CALIBRATION
    int imu_ready = ext_imu_state.online;
#else
    int imu_ready = attitude_ok;
#endif
    /* 仅开机首次确认右上安全挡，运行期不再因瞬时断联/IMU闪断/电机重试清零 */
    if (rc.online && rc.switch_position[RC_DBUS_SW_RIGHT_INDEX] == RC_DBUS_SW_UP) {
        rc_safe_seen = 1U;
    }

#ifndef MC02_GIMBAL_CALIBRATION
    g_robot_mode = rmode;
    Autotune_PollMailbox(now);
    if (g_autotune_params_dirty) {
        g_gimbal_cfg.yaw_world_kp = g_autotune_params.imu_yaw_kp;
        g_autotune_params_dirty   = 0U;
    }
#endif

    float yaw_world_rad = ext_imu_state.yaw_deg * DEG2RAD;
    float yaw_rate_rads = ext_imu_state.yaw_rate_dps * DEG2RAD;
    int was_active      = (chassis_state == RC_DRIVE || chassis_state == AUTOTUNE);

    uint32_t flags = can->Instance->IR & (FDCAN_IR_RF0L | FDCAN_IR_MRAF | FDCAN_IR_PEA |
        FDCAN_IR_PED | FDCAN_IR_ELO | FDCAN_IR_WDI | FDCAN_IR_BO | FDCAN_IR_EP | FDCAN_IR_EW);
    if (flags & FDCAN_IR_RF0L) { ++g_v4_details.bus[0].lost; }
    if (flags) { can->Instance->IR = flags; }

    int bus_off = (can->Instance->PSR & FDCAN_PSR_BO) || (can->Instance->CCCR & FDCAN_CCCR_INIT);
    if (can->Instance->CCCR & FDCAN_CCCR_INIT) {
        HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0 | FEEDER_TX_BUFFER | YAW_TX_BUFFER);
        CLEAR_BIT(can->Instance->CCCR, FDCAN_CCCR_INIT);
    }

    poll_can1_rx(can, now, bus_off, was_active, &stable_ms);

    int yaw_ok = Gimbal_EvalYawState(now, bus_off, was_active);

    unsigned online = 0U, hot_id = 0U;
    for (unsigned i = 0; i < 4U; ++i) {
        if (bus_off || (now - wheel[i].last_ms) >= WHEEL_TIMEOUT_MS) {
            wheel[i].online = 0U;
        }
        if (wheel[i].online) { ++online; }
        if (wheel[i].hot)    { hot_id = i + 1U; }
    }

    /* 解耦就绪条件：不因单轮丢帧/高温或 Yaw 重连拉停整车 */
    int ready = !bus_off && imu_ready;

    /* 实时正运动学：线速度与无延迟底盘自转角速度（原始四轮均值专供 Yaw 低滞后解耦） */
    float ch_fwd_mps       = 0.25f * (float)(wheel[0].rpm - wheel[1].rpm - wheel[2].rpm + wheel[3].rpm) * K_LIN_MPS;
    float ch_right_mps     = 0.25f * (float)(-wheel[0].rpm - wheel[1].rpm + wheel[2].rpm + wheel[3].rpm) * K_LIN_MPS;
    float omega_ch_kin     = 0.25f * (wheel[0].notch_rpm + wheel[1].notch_rpm +
                                      wheel[2].notch_rpm + wheel[3].notch_rpm) * K_YAW_RADPS;
    float omega_ch_kin_raw = 0.25f * (float)(wheel[0].rpm + wheel[1].rpm +
                                             wheel[2].rpm + wheel[3].rpm) * K_YAW_RADPS;
    float yaw_rel_rad      = g_gimbal_diag.yaw_rel_deg * DEG2RAD;
    float ch_heading_rad   = wrap_rad_f(yaw_world_rad - yaw_rel_rad);
    float a_imu_f          = attitude_ok ?  ext_imu_state.lin_acc_horiz[0] : 0.0f;
    float a_imu_r          = attitude_ok ? -ext_imu_state.lin_acc_horiz[1] : 0.0f;

    if ((now - odom_ms) >= CONTROL_MS) {
        float odt = (float)(now - odom_ms) * 0.001f;
        odom_ms = now;
        if (online == 4U && yaw_ok && attitude_ok) {
            Autotune_UpdateOdometry(ch_fwd_mps, ch_right_mps, ch_heading_rad, odt);
        }
    }

    int can2_bus_off = (hfdcan2.Instance->PSR & FDCAN_PSR_BO) || (hfdcan2.Instance->CCCR & FDCAN_CCCR_INIT);
    Gimbal_PollCan2Rx(&hfdcan2, now);

#ifdef MC02_GIMBAL_CALIBRATION
    rmode        = step_calibration_mode(now, &rc, 0, rmode, online, hot_id, ready, was_active, yaw_ok);
    g_robot_mode = rmode;
#endif

    int active = ready && rc_cfg.enable && rc_safe_seen && rmode != ROBOT_MODE_SAFE;
    if ((!active || !attitude_ok || rmode != ROBOT_MODE_NORMAL) && Autotune_IsActive()) {
        Autotune_Abort();
    }
    Autotune_StepManeuver(now, yaw_world_rad, &at_cmd);

    if (was_active && !active) {
        const char *reason = NULL;
        if (bus_off)         { reason = "CAN1"; }
        else if (!rc.online) { reason = "LINK_LOST"; }
        else if (!imu_ready) { reason = "GYRO_STALE"; }
        if (reason) {
            fault     = reason;
            fault_ms  = now;
            fault_id  = 0U;
            fault_rpm = 0;
            fault_cmd = 0;
        }
    }

    uint32_t next_state = active ? (at_cmd.active ? AUTOTUNE : RC_DRIVE) : (ready ? READY : WAIT);
    int transition      = (was_active || active) && (next_state != chassis_state);
    chassis_state       = next_state;

    if (transition) {
        if (can->Instance->TXBRP & FDCAN_TX_BUFFER0) {
            HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0);
        }
        for (unsigned i = 0; i < 4U; ++i) {
            wheel[i].cmd           = 0;
            wheel[i].target        = 0;
            wheel[i].window_counts = 0;
            wheel[i].average       = 0;
            wheel_int[i]           = 0.0f;
            d_rpm_lpf[i]           = 0.0f;
            prev_notch_rpm[i]      = wheel[i].notch_rpm;
        }
        measure_ms       = now;
        hold_heading_rad = ch_heading_rad;
        heading_err_deg  = 0.0f;
        heading_corr_rpm = 0.0f;
        prev_vx_w = prev_vy_w = prev_wz = 0.0f;
        acc_vx_w  = acc_vy_w  = acc_wz  = 0.0f;
        spin_omega_ref   = 0.0f;
        prev_spin_active = 0U;
        Gimbal_ResetYawWorldIntegral();
        g_v4_details.system.drive_active = 0U;
        g_v4_details.system.heading_lock = 0U;
    } else if (active && (now - measure_ms) >= 150U) {
        for (unsigned i = 0; i < 4U; ++i) {
            wheel[i].average = (int)((int64_t)wheel[i].window_counts * 60000 /
                                     (COUNTS * (int)(now - measure_ms)));
            wheel[i].window_counts = 0;
        }
        measure_ms = now;
    }

    /* 修复时序：先同步雷达硬件/挡位 -> 消费 USB 新包 -> 再统一判定 TTL 超时与状态位 */
    radar_telemetry_in_t rin = {
        .now_ms               = now,
        .vx_chassis_mps       = ch_fwd_mps,
        .vy_chassis_mps       = -ch_right_mps,
        .wz_chassis_rads      = omega_ch_kin,
        .chassis_yaw_rad      = ch_heading_rad,
        .gimbal_rel_yaw_rad   = yaw_rel_rad,
        .gimbal_rel_vel_rads  = g_gimbal_diag.yaw_motor.speed,
        .gimbal_world_w_rads  = yaw_rate_rads,
        .chassis_world_w_rads = omega_ch_kin,
        .rmode                = rmode,
        .chassis_ready_drive  = (uint8_t)(chassis_state == RC_DRIVE),
        .imu_ok               = (uint8_t)attitude_ok,
        .can_ok               = (uint8_t)(!bus_off),
        .rc_ok                = (uint8_t)(rc.online && rmode != ROBOT_MODE_SAFE),
        .encoder_ok           = (uint8_t)yaw_ok,
        .limit_or_overtemp    = 0U
    };
    Autotune_GetRadarOdometry(&rin.odom_x_m, &rin.odom_y_m);
    Radar_SyncGearAndHw(&rin);

    int gimbal_ready = attitude_ok && chassis_state == RC_DRIVE && g_gimbal_cfg.yaw_world_stab_enable &&
                       g_gimbal_diag.yaw_motor.phase == DM_PHASE_RUNNING &&
                       Gimbal_IsPitchReadyForVision(now, &hfdcan2);
    Vision_PollInputs(now, gimbal_ready);
    Radar_FinalizeStatus();

    /* 1. 底盘 500 Hz 闭环控制与 CAN1 0x200 下发 */
    step_chassis_control(can, now, &sent_ms, bus_off, active, transition, online,
                         rmode, &rc, ch_heading_rad, yaw_rel_rad, omega_ch_kin);

    /* 2. 云台 Pitch (1000 Hz) 与双摩擦轮 (1000 Hz) 更新，再判拨弹盘联锁 */
    Gimbal_Update(&hfdcan2, now, &rc, rmode, active);
#ifdef MC02_GIMBAL_CALIBRATION
    Friction_Update(&hfdcan2, now, ROBOT_MODE_SAFE, 0, 1);
#else
    Friction_Update(&hfdcan2, now, rmode, chassis_state == RC_DRIVE, !active);
#endif

    /* 3. 拨弹盘 250 Hz 闭环与自动反转退弹 */
    Feeder_Update(can, now, rmode,
                  chassis_state == RC_DRIVE,
                  g_gimbal_diag.pitch_phase == PITCH_RUNNING,
                  Vision_IsTrackingActive(),
                  bus_off);

    /* 4. 云台 Yaw 1000 Hz 世界自稳 + 时延对齐滑移补偿解耦 + 20 kHz 硬件 MIT */
    Gimbal_UpdateYaw(can, now, bus_off, &rc, rmode, active,
                     chassis_state == AUTOTUNE, at_cmd.target_world_yaw_rad,
                     omega_ch_kin_raw, online == 4U, stable_ms);

    /* 5. 200 Hz 被动辨识采集、USB 上行合包与 UART10 100 Hz DMA 遥测 */
    record_gimbal_log(now, online, rmode, attitude_ok, yaw_rate_rads);

    uint8_t vision_status = attitude_ok ? (VISION_ST_YAW_VALID | VISION_ST_PITCH_VALID) : 0U;
    Vision_SendState(now, yaw_world_rad, yaw_rate_rads,
                     ext_imu_state.pitch_up_deg * DEG2RAD,
                     ext_imu_state.pitch_rate_dps * DEG2RAD,
                     vision_status);

    send_v4_telemetry(now, &rc, rmode, active, attitude_ok, yaw_ok,
                      ch_fwd_mps, ch_right_mps, ch_heading_rad,
                      yaw_rel_rad, omega_ch_kin, a_imu_f, a_imu_r);

    if (now != last_tick && LL_IWDG_IsReady(IWDG1)) {
        LL_IWDG_ReloadCounter(IWDG1);
    }
    last_tick = now;

    /* 状态灯按毫秒级推进波形（仅 RGB 变化时经 SPI6_IT 异步提交）；SWD 报告仅在事件跳变时生成 */
    if (!led_updated || now != last_led_ms || last_report_state != chassis_state) {
        led_updated = 1U;
        last_led_ms = now;
        const dm_motor_t *ym = (const dm_motor_t *)&g_gimbal_diag.yaw_motor;
        const dm_motor_t *pm = (const dm_motor_t *)&g_gimbal_diag.pitch_motor;
        chassis_led_input_t led_in = {
            .now_ms              = now,
            .chassis_state       = (uint8_t)chassis_state,
            .robot_mode          = (uint8_t)rmode,
            .can1_bus_off        = (uint8_t)(bus_off != 0),
            .can2_bus_off        = (uint8_t)(can2_bus_off != 0),
            .imu_online          = (uint8_t)(ext_imu_state.online != 0U),
            .imu_attitude_ok     = (uint8_t)(attitude_ok != 0),
            .imu_mag_aiding      = (uint8_t)(ext_imu_state.config_status == EXT_IMU_CFG_MAG_AIDING),
            .rc_uart_ready       = rc_ready,
            .rc_online           = rc.online,
            .rc_safe_seen        = rc_safe_seen,
            .rc_cfg_enable       = (uint8_t)(rc_cfg.enable != 0),
            .wheels_online_count = (uint8_t)online,
            .wheels_hot          = (uint8_t)(hot_id != 0U),
            .yaw_ok              = (uint8_t)(yaw_ok != 0),
            .yaw_fault           = (uint8_t)(ym->status_seen && ym->motor_state > 1U),
            .pitch_online        = g_gimbal_diag.pitch_online,
            .pitch_fault         = (uint8_t)(pm->status_seen && pm->motor_state > 1U),
            .fric_online         = (uint8_t)(g_friction_diag.online[0] && g_friction_diag.online[1]),
            .fric_ready          = (uint8_t)(Friction_IsReadyToFire() != 0),
            .feeder_online       = (uint8_t)(g_feeder.frames != 0U && (now - g_feeder.last_ms) < FEEDER_TIMEOUT_MS),
            .feeder_active       = (uint8_t)(g_feeder.goal > 0),
            .feeder_recovering   = (uint8_t)(g_feeder.recovery != FEED_NORMAL),
            .vision_tracking     = (uint8_t)(Vision_IsTrackingActive() != 0),
            .cruise_phase        = g_gimbal_diag.cruise_phase,
            .radar_active        = (uint8_t)(Radar_IsMotionActive() != 0),
            .radar_indep_spin    = g_radar_state.indep_spin,
            .radar_faults        = g_radar_state.faults,
            .autotune_braking    = (uint8_t)(at_cmd.braking != 0),
#ifdef MC02_GIMBAL_CALIBRATION
            .cal_state           = (uint8_t)(calibration.state + 1U),
            .cal_error           = (uint8_t)(calibration.error != 0U),
#endif
        };
        c620_status_color = ChassisLed_Update(&chassis_led, &led_in);
    }
    chassis_led_code_t  led_code  = ChassisLed_GetCode(&chassis_led);
    chassis_led_alert_t led_alert = ChassisLed_GetAlert(&chassis_led);
    if (last_report_state != chassis_state ||
        last_report_fault_ms != fault_ms ||
        last_report_feed_fault != g_feeder.fault ||
        last_report_led_code != (uint32_t)led_code ||
        last_report_led_alert != (uint32_t)led_alert) {
        last_report_state      = chassis_state;
        last_report_fault_ms   = fault_ms;
        last_report_feed_fault = g_feeder.fault;
        last_report_led_code   = (uint32_t)led_code;
        last_report_led_alert  = (uint32_t)led_alert;
        update_swd_report_on_event(now, online, &rc, rmode, attitude_ok, yaw_ok);
    }
}
