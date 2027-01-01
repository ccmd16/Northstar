#include "main.h"
#include "autotune_bridge.h"
#include "dm_motor.h"
#include "ext_imu.h"
#include "friction_ctrl.h"
#include "gimbal_ctrl.h"
#include "ns_rs485_rt.h"
#include "radar_comm.h"
#include "rc_dbus.h"
#include "robot_mode.h"
#include "telemetry_details.h"
#include "upper_bmi088.h"
#include "upper_rs485.h"
#include "vision_comm.h"

#include <math.h>
#include <string.h>

/*
 * Northstar Upper MC02-H7 Gimbal Head Application (STM32H723VG @ 520 MHz)
 *
 * Hardware on Upper MC02 (verified Northstar bus table):
 *   - FDCAN1 (PD0/PD1, 1 Mbps):
 *       * Pitch DM-J4310-2EC (TX 0x003, RX 0x013, MIT mode, TX_BUFFER0)
 *       * Dual RM 3510 + 820R friction wheels (TX 0x200, RX 0x201/0x202, TX_BUFFER1)
 *   - USART1 (PA10, 921600 DMA): Head HI14R3-URT-000 (1000 Hz HI91, Falcon_sentry mount matrix)
 *   - USB OTG HS (USB-C CDC): Vision MPC 0x02/0x82 (500 Hz) + Radar 0x83/0x84 compatibility
 *   - USART2-485 (PD4 DE, PD5 TX, PD6 RX, 921600): 500 Hz Slave link to Lower MC02
 *   - PA15: Local hardware E-stop input (active low)
 *   - IWDG1: 100 ms hardware watchdog
 */

#define UPPER_DEG2RAD 0.01745329252f

volatile robot_mode_t g_robot_mode = ROBOT_MODE_SAFE;
v4_details_t          g_v4_details;
uint32_t              c620_status_color = 0x000018U; /* Blue: waiting RS485 */

/* Provide default autotune params referenced by gimbal_ctrl.c */
autotune_params_t g_autotune_params = {
    .imu_yaw_ki = 0.8f,
    .imu_yaw_kd = 0.18f,
    .yaw_mit_kd = 0.60f,
};

int16_t rc_dbus_apply_deadband(int16_t value)
{
    return (value > -10 && value < 10) ? 0 : value;
}

/* SWD-visible Upper board diagnostics */
typedef struct {
    uint32_t rs485_rx_ok;
    uint32_t rs485_rx_err;
    uint32_t rs485_tx_ok;
    uint8_t  rs485_online;
    uint8_t  imu_online;
    uint8_t  imu_valid;
    uint8_t  pitch_running;
    uint8_t  fric_ready;
    uint8_t  vision_ready;
    uint8_t  vision_tracking;
    uint8_t  robot_mode;
    uint8_t  yaw_cmd_mode;
    uint8_t  upper_faults;
    float    head_yaw_deg;
    float    head_pitch_up_deg;
    float    pitch_enc_deg;
    float    yaw_rel_deg;
    int16_t  fric_rpm[2];
    int16_t  feeder_rpm;
} northstar_upper_diag_t;

volatile northstar_upper_diag_t g_upper_diag;

static uint8_t                s_inited = 0U;
static ns_rs485_master_msg_t  s_master;
static rc_dbus_state_t        s_virtual_rc;

static void upper_iwdg_init_100ms(void)
{
#ifdef DEBUG
    __HAL_DBGMCU_FREEZE_IWDG1();
#endif
    IWDG1->KR  = 0x0000CCCCUL;
    IWDG1->KR  = 0x00005555UL;
    IWDG1->PR  = 2UL;   /* /16 -> 32 kHz / 16 = 2 kHz */
    IWDG1->RLR = 199UL; /* 100 ms */
    uint32_t guard = 500000UL;
    while (IWDG1->SR != 0UL && guard > 0UL) { --guard; }
    IWDG1->KR  = 0x0000AAAAUL;
}

static void upper_iwdg_feed(void)
{
    IWDG1->KR = 0x0000AAAAUL;
}

static robot_mode_t sanitize_robot_mode(uint8_t raw)
{
    switch (raw) {
    case ROBOT_MODE_NORMAL:
    case ROBOT_MODE_SPINTOP:
    case ROBOT_MODE_NORMAL_TRACK:
    case ROBOT_MODE_TRACK_FIRE:
    case ROBOT_MODE_MANUAL_FEED:
    case ROBOT_MODE_MANUAL_FRIC:
        return (robot_mode_t)raw;
    default:
        return ROBOT_MODE_SAFE;
    }
}

static void build_virtual_rc(const ns_rs485_master_msg_t *m, int rs_online)
{
    memset(&s_virtual_rc, 0, sizeof(s_virtual_rc));
    if (!rs_online || m == NULL) {
        return;
    }
    s_virtual_rc.online = (uint8_t)((m->flags & NS_MFLAG_RC_FRESH) != 0U);
    s_virtual_rc.channel[RC_DBUS_CH_PITCH] = m->rc_pitch_stick;
    s_virtual_rc.channel[RC_DBUS_CH_YAW]   = m->rc_yaw_stick;
}

static void build_slave_reply(uint32_t now_ms,
                              const FDCAN_HandleTypeDef *can1,
                              int drive_active,
                              int hard_estop,
                              int imu_ok,
                              int pitch_ready,
                              ns_rs485_slave_msg_t *out)
{
    memset(out, 0, sizeof(*out));
    out->echo_seq = s_master.seq;

    uint8_t uflags = 0U;
    if (imu_ok)                    { uflags |= NS_UFLAG_IMU_VALID; }
    if (pitch_ready)               { uflags |= NS_UFLAG_PITCH_RUNNING; }
    if (Friction_IsReadyToFire())  { uflags |= NS_UFLAG_FRIC_READY; }
    if (Vision_IsTrackingActive()) { uflags |= NS_UFLAG_VIS_TRACKING; }
    if (g_vision_state.online)     { uflags |= NS_UFLAG_VIS_ONLINE; }
    if (hard_estop)                { uflags |= NS_UFLAG_UPPER_ESTOP; }
    uflags |= (uint8_t)((g_gimbal_diag.cruise_phase & 0x03U) << NS_UFLAG_CRUISE_SHIFT);
    out->upper_flags = uflags;

    uint8_t ufaults = 0U;
    if (ext_imu_state.config_status == EXT_IMU_CFG_MAG_AIDING) { ufaults |= NS_UFAULT_IMU_MAG; }
    if (!imu_ok)                                               { ufaults |= NS_UFAULT_IMU_OFFLINE; }
    if (!g_gimbal_diag.pitch_online)                           { ufaults |= NS_UFAULT_PITCH_OFFLINE; }
    if (!g_friction_diag.online[0] || !g_friction_diag.online[1]) { ufaults |= NS_UFAULT_FRIC_OFFLINE; }
    if ((can1->Instance->PSR & FDCAN_PSR_BO) || (can1->Instance->CCCR & FDCAN_CCCR_INIT)) {
        ufaults |= NS_UFAULT_CAN1_BUSOFF;
    }
    out->upper_faults = ufaults;

    if (imu_ok) {
        out->head_yaw_rad       = ext_imu_state.yaw_deg * UPPER_DEG2RAD;
        out->head_yaw_rate_rads = ext_imu_state.yaw_rate_dps * UPPER_DEG2RAD;
    }
    out->pitch_enc_rad = g_gimbal_diag.pitch_enc_deg * UPPER_DEG2RAD;
    out->fric_rpm_avg  = (int16_t)lroundf(0.5f * (fabsf(g_friction_diag.rpm_lpf[0]) +
                                                  fabsf(g_friction_diag.rpm_lpf[1])));

    /* Decide Yaw command mode & feedforward for Lower MC02 */
    if (!drive_active || hard_estop || !imu_ok || g_robot_mode == ROBOT_MODE_SAFE) {
        out->yaw_cmd_mode = (uint8_t)NS_YAW_CMD_DISABLE;
    } else if (robot_mode_is_track(g_robot_mode)) {
        if (Vision_IsTrackingActive()) {
            out->yaw_cmd_mode     = (uint8_t)NS_YAW_CMD_WORLD_TRACK;
            out->yaw_target_rad   = g_vision_state.target_yaw_rad;
            out->yaw_vel_ff_rads  = g_gimbal_cfg.yaw_vis_vel_ff_gain * g_vision_state.yaw_vel_ff_rads;
            out->yaw_acc_ff_rads2 = g_vision_state.yaw_accel_ff_rad_s2;
        } else if (g_gimbal_diag.cruise_phase == CRUISE_SWEEP) {
            /* Exact Falcon_sentry cubic ramp to 120 deg/s CCW */
            const float ramp_s = 0.2f;
            float t = fminf(1.0f, (float)(now_ms - g_gimbal_diag.cruise_phase_ms) * 0.001f / ramp_s);
            float rate = 120.0f * UPPER_DEG2RAD;
            out->yaw_cmd_mode     = (uint8_t)NS_YAW_CMD_WORLD_CRUISE;
            out->yaw_vel_ff_rads  = rate * t * t * (3.0f - 2.0f * t);
            out->yaw_acc_ff_rads2 = rate * (6.0f / ramp_s) * t * (1.0f - t);
        } else {
            out->yaw_cmd_mode     = (uint8_t)NS_YAW_CMD_WORLD_HOLD;
        }
    } else {
        out->yaw_cmd_mode = (uint8_t)NS_YAW_CMD_WORLD_MANUAL;
    }
}

void M3508_Update(FDCAN_HandleTypeDef *can1)
{
    if (!s_inited) {
        GPIO_InitTypeDef stop_key = {
            .Pin = GPIO_PIN_15, .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP
        };
        HAL_GPIO_Init(GPIOA, &stop_key);

        memset(&g_v4_details, 0, sizeof(g_v4_details));
        memset((void *)&g_upper_diag, 0, sizeof(g_upper_diag));
        memset(&s_master, 0, sizeof(s_master));
        memset(&s_virtual_rc, 0, sizeof(s_virtual_rc));

        ext_imu_init();
        (void)UpperBmi088_Init();
        Gimbal_Init();
        Friction_Init();
        Vision_Init();
        Radar_Init();
        UpperRs485_Init();
        upper_iwdg_init_100ms();
        s_inited = 1U;
    }

    uint32_t now_ms = HAL_GetTick();
    upper_iwdg_feed();

    /* 1. Head IMU update: prefer external HI14R3 on USART1 if present, else onboard BMI088 (SPI2) */
    ext_imu_update();
    if (ext_imu_state.rx_bytes == 0U) {
        UpperBmi088_Update(now_ms);
    }
    int imu_ok = (ext_imu_state.online != 0U && ext_imu_state.attitude_valid != 0U);

    /* 2. RS485 Master command from Lower MC02 */
    int got_master = UpperRs485_Poll(now_ms, &s_master);
    int rs_online  = UpperRs485_IsOnline(now_ms);

    int local_estop = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) ? 1 : 0;
    int hard_estop  = local_estop || (rs_online && ((s_master.flags & NS_MFLAG_HARD_ESTOP) != 0U));

    if (!rs_online || hard_estop || !imu_ok) {
        g_robot_mode = ROBOT_MODE_SAFE;
    } else {
        g_robot_mode = sanitize_robot_mode(s_master.robot_mode);
    }

    int allow_drive = rs_online && !hard_estop && imu_ok &&
                      ((s_master.flags & NS_MFLAG_GIMBAL_ALLOW) != 0U) &&
                      (g_robot_mode != ROBOT_MODE_SAFE);

    build_virtual_rc(&s_master, rs_online);

    /* 3. Drain Upper FDCAN1 RxFIFO0 (Pitch 0x013 + Dual Friction 0x201/0x202) */
    Gimbal_PollCan2Rx(can1, now_ms);

    /* 4. Vision USB CDC 0x02 input polling */
    int pitch_ready = Gimbal_IsPitchReadyForVision(now_ms, can1);
    int yaw_running = rs_online && ((s_master.flags & NS_MFLAG_YAW_RUNNING) != 0U);
    int gimbal_ready = allow_drive && imu_ok && pitch_ready && yaw_running;
    Vision_PollInputs(now_ms, gimbal_ready);

    /* Keep radar state coherent for 0x83/0x84 USB framing compatibility */
    {
        radar_telemetry_in_t rin;
        memset(&rin, 0, sizeof(rin));
        rin.now_ms              = now_ms;
        rin.rmode               = g_robot_mode;
        rin.chassis_ready_drive = (uint8_t)allow_drive;
        rin.imu_ok              = (uint8_t)imu_ok;
        rin.can_ok              = (uint8_t)!(can1->Instance->PSR & FDCAN_PSR_BO);
        rin.rc_ok               = (uint8_t)(rs_online && ((s_master.flags & NS_MFLAG_RC_FRESH) != 0U));
        rin.encoder_ok          = (uint8_t)(rs_online && ((s_master.flags & NS_MFLAG_YAW_ONLINE) != 0U));
        rin.gimbal_rel_yaw_rad  = s_master.yaw_rel_rad;
        rin.gimbal_rel_vel_rads = s_master.yaw_motor_vel_rads;
        rin.gimbal_world_w_rads = imu_ok ? (ext_imu_state.yaw_rate_dps * UPPER_DEG2RAD) : 0.0f;
        rin.chassis_world_w_rads = s_master.chassis_omega_rads;
        Radar_Update(&rin);
    }

    /* 5. Pitch 1000 Hz (Upper CAN1 TX_BUFFER0) + Friction 1000 Hz (Upper CAN1 TX_BUFFER1) */
    Gimbal_Update(can1, now_ms, &s_virtual_rc, g_robot_mode, allow_drive);
    Friction_Update(can1, now_ms, g_robot_mode, allow_drive, hard_estop);

    /* Refresh pitch_ready after Gimbal_Update */
    pitch_ready = Gimbal_IsPitchReadyForVision(now_ms, can1);

    /* 6. Immediately reply to Lower MC02 over RS485 upon every Master frame */
    ns_rs485_slave_msg_t reply;
    build_slave_reply(now_ms, can1, allow_drive, hard_estop, imu_ok, pitch_ready, &reply);
    if (got_master) {
        (void)UpperRs485_SendSlave(&reply);
    }

    /* 7. USB CDC 0x82 Vision feedback @ 500 Hz (exact Falcon_sentry protocol) */
    uint8_t vis_flags = imu_ok ? (VISION_ST_YAW_VALID | VISION_ST_PITCH_VALID) : 0U;
    Vision_SendState(now_ms,
                     ext_imu_state.yaw_deg * UPPER_DEG2RAD,
                     ext_imu_state.yaw_rate_dps * UPPER_DEG2RAD,
                     ext_imu_state.pitch_up_deg * UPPER_DEG2RAD,
                     ext_imu_state.pitch_rate_dps * UPPER_DEG2RAD,
                     vis_flags);

    /* 8. Update SWD diagnostic struct and WS2812 status LED */
    g_upper_diag.rs485_rx_ok      = UpperRs485_RxOkCount();
    g_upper_diag.rs485_rx_err     = UpperRs485_RxErrCount();
    g_upper_diag.rs485_tx_ok      = UpperRs485_TxCount();
    g_upper_diag.rs485_online     = (uint8_t)rs_online;
    g_upper_diag.imu_online       = (uint8_t)ext_imu_state.online;
    g_upper_diag.imu_valid        = (uint8_t)imu_ok;
    g_upper_diag.pitch_running    = (uint8_t)pitch_ready;
    g_upper_diag.fric_ready       = (uint8_t)Friction_IsReadyToFire();
    g_upper_diag.vision_ready     = g_vision_state.ready;
    g_upper_diag.vision_tracking  = g_vision_state.active_tracking;
    g_upper_diag.robot_mode       = (uint8_t)g_robot_mode;
    g_upper_diag.yaw_cmd_mode     = reply.yaw_cmd_mode;
    g_upper_diag.upper_faults     = reply.upper_faults;
    g_upper_diag.head_yaw_deg     = ext_imu_state.yaw_deg;
    g_upper_diag.head_pitch_up_deg = ext_imu_state.pitch_up_deg;
    g_upper_diag.pitch_enc_deg    = g_gimbal_diag.pitch_enc_deg;
    g_upper_diag.yaw_rel_deg      = s_master.yaw_rel_rad * 57.295779513f;
    g_upper_diag.fric_rpm[0]      = g_friction_diag.rpm[0];
    g_upper_diag.fric_rpm[1]      = g_friction_diag.rpm[1];
    g_upper_diag.feeder_rpm       = s_master.feeder_rpm;

    if (hard_estop || !imu_ok) {
        c620_status_color = 0x180000U; /* Red: E-stop or HI14R3 fault */
    } else if (!rs_online) {
        c620_status_color = 0x000018U; /* Blue: Waiting RS485 from Lower MC02 */
    } else if (Vision_IsTrackingActive()) {
        c620_status_color = 0x181800U; /* Yellow: Vision MPC active tracking */
    } else if (allow_drive && pitch_ready) {
        c620_status_color = 0x001818U; /* Cyan: Gimbal armed & running */
    } else {
        c620_status_color = 0x001800U; /* Green: Ready / SAFE */
    }
}
