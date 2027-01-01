#include "autotune_bridge.h"
#include "gimbal_ctrl.h"
#include "radar_comm.h"
#include "ext_imu.h"
#include "friction_ctrl.h"
#include "vision_comm.h"
#include "usbd_cdc_if.h"

#include <math.h>
#include <string.h>

#define CMD_PING             1U
#define CMD_RESET_ODOM       3U

#define PCMD_STOP_ABORT      0x10U
#define PCMD_SET_TUNE_PARAMS 0x11U
#define PCMD_RESET_DEFAULT   0x12U
#define PCMD_RUN_MANEUVER    0x13U

#define AT_GEAR_RATIO        15.76f
#define AT_K_YAW_RADPS       ((3.14159265f / 30.0f) / 50.99f)

volatile autotune_swd_mailbox_t g_dbg_mailbox = {
    .magic = AUTOTUNE_SWD_MAGIC,
    .seq = 0U,
    .ack_seq = 0U,
    .cmd_id = 0U,
};

static const autotune_params_t kDefaultParams = {
    /* 合并原 wheel_kp(2.30) + wheel_mit_kd(46.0)*pi/30(4.817) = 7.12，消除共线重复 P 项 */
    .wheel_kp            = 7.12f,
    .wheel_ki            = 34.0f,
    .wheel_kd            = 0.035f,
    .wheel_ff_current    = 650.0f,
    .wheel_max_current   = 8000.0f,
    .imu_yaw_kp          = GIMBAL_YAW_WORLD_KP,
    .imu_yaw_ki          = 0.8f,
    .imu_yaw_kd          = 0.18f,
    .heading_kp          = 1200.0f,
    .heading_kd          = 15.0f,
    .spintop_lead_s      = 0.029f,  /* 两点实测线性零跑偏解: 0.000s->-10.66deg, 0.020s->-3.34deg => 0.029s */
    .max_wheel_rpm       = 5400.0f,
    .max_translate_rpm   = 2600.0f,
    .spintop_base_rpm    = 6.0f / AT_K_YAW_RADPS,
    .spintop_target_rads = 6.0f,
    .wheel_mit_kp        = 0.0f,    /* 已合并至单环速度 PID，保留字段维持 76 B 协议兼容 */
    .wheel_mit_kd        = 0.0f,
    .yaw_mit_kd          = 0.60f,
};

autotune_params_t g_autotune_params;
volatile uint8_t  g_autotune_params_dirty = 0U;

/* DMA1 TX buffer in RAM_D2 (non-DTCM)，直接填充 uart10_dma.main 避免 372 B 双份缓冲与每周期拷贝 */
extern USBD_HandleTypeDef hUsbDeviceHS;
v4_details_t g_v4_details;
typedef struct {
    v4_detail_frame_t extra[V4_DETAIL_MAX_BATCH];
    v4_telemetry_frame_t main;
} telemetry_dma_t;
static telemetry_dma_t uart10_dma __attribute__((section(".uart10_tx_dma"), aligned(32)));
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2;

_Static_assert(offsetof(telemetry_dma_t, main) == V4_DETAIL_MAX_BATCH * sizeof(v4_detail_frame_t), "DMA offset");
_Static_assert(sizeof(telemetry_dma_t) == 628U, "DMA size");
_Static_assert(sizeof(telemetry_dma_t) * 10U * UART10_DEFAULT_RATE_HZ <= UART10_TELEMETRY_BAUD,
               "UART10 default 8N1 bandwidth");

static struct {
    uint16_t report_rate_hz;
    uint16_t report_period_ms;
    uint16_t rx_cmd_count;
    uint16_t last_rx_seq;
    uint32_t tx_seq;
    uint32_t last_tx_ms;
    uint8_t  next_topic;

    /* Odometry */
    float    x_m;
    float    y_m;
    float    distance_m;

    /* Active autonomous maneuver */
    uint8_t  active;
    uint8_t  maneuver_type;
    uint8_t  spintop;
    uint8_t  fence_braking;
    uint32_t brake_start_ms;
    uint16_t leg_ms;
    float    vx_norm;
    float    vy_norm;
    float    wz_norm;
    float    fence_m;
    uint32_t start_ms;
    float    origin_x;
    float    origin_y;
    float    locked_world_yaw_rad;
    uint8_t  yaw_locked;
} at;

static float clampf(float v, float lo, float hi)
{
    if (!isfinite(v)) { return lo; }
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void sanitize_params(autotune_params_t *p)
{
    p->wheel_kp            = clampf(p->wheel_kp, 0.0f, 24.0f);
    p->wheel_ki            = clampf(p->wheel_ki, 0.0f, 80.0f);
    p->wheel_kd            = clampf(p->wheel_kd, 0.0f, 0.50f);
    p->wheel_ff_current    = clampf(p->wheel_ff_current, 0.0f, 1800.0f);
    p->wheel_max_current   = clampf(p->wheel_max_current, 1200.0f, 11000.0f);
    p->imu_yaw_kp          = clampf(p->imu_yaw_kp, 1.0f, 28.0f);
    p->imu_yaw_ki          = clampf(p->imu_yaw_ki, 0.0f, 12.0f);
    p->imu_yaw_kd          = clampf(p->imu_yaw_kd, 0.0f, 0.25f);
    p->heading_kp          = clampf(p->heading_kp, 0.0f, 4500.0f);
    p->heading_kd          = clampf(p->heading_kd, 0.0f, 1000.0f);
    p->spintop_lead_s      = clampf(p->spintop_lead_s, -0.12f, 0.15f);
    p->max_wheel_rpm       = clampf(p->max_wheel_rpm, 800.0f, 6800.0f);
    p->max_translate_rpm   = clampf(p->max_translate_rpm, 500.0f, 4200.0f);
    p->spintop_target_rads = clampf(p->spintop_target_rads, 1.5f, 9.0f);
    p->spintop_base_rpm    = p->spintop_target_rads / AT_K_YAW_RADPS;
    p->wheel_mit_kp        = 0.0f;
    p->wheel_mit_kd        = 0.0f;
    p->reserved            = 0.0f;
    /* DM-J4310 硬件安全上限：严禁误发 J8006 的 3.35 阻尼 */
    p->yaw_mit_kd          = clampf(p->yaw_mit_kd, 0.18f, 0.70f);
}

void Autotune_Init(void)
{
    memset(&at, 0, sizeof(at));
    memset(&g_v4_details, 0, sizeof(g_v4_details));
    /* 已移除外设的诊断占位字段在初始化时设置一次即可 */
    g_v4_details.pitch.rid51_age_ms = V4_AGE_UNKNOWN;
    g_v4_details.nav.bmi_age_ms     = V4_AGE_UNKNOWN;
    g_autotune_params = kDefaultParams;
    sanitize_params(&g_autotune_params);
    at.report_rate_hz = UART10_DEFAULT_RATE_HZ;
    at.report_period_ms = UART10_DEFAULT_PERIOD_MS;
    g_dbg_mailbox.magic = AUTOTUNE_SWD_MAGIC;
    g_dbg_mailbox.seq = 0U;
    g_dbg_mailbox.ack_seq = 0U;
    g_dbg_mailbox.cmd_id = 0U;
}

void Autotune_Abort(void)
{
    at.active = 0U;
    at.maneuver_type = AT_MANEUVER_STOP;
    at.spintop = 0U;
    at.fence_braking = 0U;
    at.brake_start_ms = 0U;
    at.yaw_locked = 0U;
}

int Autotune_IsActive(void)
{
    return at.active != 0U;
}

static void dispatch_cmd(uint8_t cmd_id,
                         uint16_t seq,
                         const uint8_t *payload,
                         size_t payload_len,
                         uint32_t now_ms)
{
    at.last_rx_seq = seq;
    at.rx_cmd_count++;

    switch (cmd_id) {
    case CMD_PING:
        break;
    case CMD_RESET_ODOM:
        at.x_m = at.y_m = at.distance_m = 0.0f;
        break;
    case PCMD_STOP_ABORT:
        Autotune_Abort();
        break;
    case PCMD_RESET_DEFAULT:
        g_autotune_params = kDefaultParams;
        sanitize_params(&g_autotune_params);
        g_autotune_params_dirty = 1U;
        break;
    case PCMD_SET_TUNE_PARAMS:
        if (payload != NULL && payload_len == sizeof(autotune_params_t)) {
            autotune_params_t cand;
            memcpy(&cand, payload, sizeof(cand));
            sanitize_params(&cand);
            g_autotune_params = cand;
            g_autotune_params_dirty = 1U;
        }
        break;
    case PCMD_RUN_MANEUVER:
        if (g_robot_mode != ROBOT_MODE_NORMAL) {
            Autotune_Abort();
            break;
        }
        if (payload != NULL && payload_len == sizeof(autotune_maneuver_req_t)) {
            autotune_maneuver_req_t req;
            memcpy(&req, payload, sizeof(req));
            if (req.maneuver_type == AT_MANEUVER_STOP || req.maneuver_type > AT_MANEUVER_STRAFE_ROUNDTRIP ||
                !isfinite(req.vx_norm) || !isfinite(req.vy_norm) || !isfinite(req.wz_norm) || !isfinite(req.fence_m)) {
                Autotune_Abort();
                break;
            }
            if (at.fence_braking) { break; }
            at.maneuver_type = req.maneuver_type;
            at.spintop = (req.spintop != 0U || req.maneuver_type == AT_MANEUVER_SPINTOP_ROUNDTRIP) ? 1U : 0U;
            at.leg_ms = (req.leg_ms < 100U) ? 100U : ((req.leg_ms > 2000U) ? 2000U : req.leg_ms);
            at.vx_norm = clampf(req.vx_norm, -1.0f, 1.0f);
            at.vy_norm = clampf(req.vy_norm, -1.0f, 1.0f);
            at.wz_norm = clampf(req.wz_norm, -1.0f, 1.0f);
            at.fence_m = clampf(req.fence_m, 0.25f, 2.50f);
            at.start_ms = now_ms;
            at.origin_x = at.x_m;
            at.origin_y = at.y_m;
            at.yaw_locked = 0U;
            at.active = 1U;
        }
        break;
    default:
        break;
    }
}

void Autotune_PollMailbox(uint32_t now_ms)
{
    uint32_t m_seq = g_dbg_mailbox.seq;
    if (m_seq != g_dbg_mailbox.ack_seq) {
        uint8_t cmd_id = (uint8_t)(g_dbg_mailbox.cmd_id & 0xFFU);
        if (cmd_id == PCMD_SET_TUNE_PARAMS) {
            uint8_t tmp[76];
            memcpy(tmp, (const void *)g_dbg_mailbox.tune_payload, sizeof(tmp));
            dispatch_cmd(cmd_id, (uint16_t)m_seq, tmp, sizeof(tmp), now_ms);
        } else if (cmd_id == PCMD_RUN_MANEUVER) {
            uint8_t tmp[20];
            memcpy(tmp, (const void *)g_dbg_mailbox.maneuver_payload, sizeof(tmp));
            dispatch_cmd(cmd_id, (uint16_t)m_seq, tmp, sizeof(tmp), now_ms);
        } else {
            dispatch_cmd(cmd_id, (uint16_t)m_seq, NULL, 0U, now_ms);
        }
        g_dbg_mailbox.ack_seq = m_seq;
    }
}

void Autotune_UpdateOdometry(float forward_mps, float right_mps, float chassis_heading_rad, float dt_s)
{
    if (dt_s <= 0.0f || dt_s > 0.05f || !isfinite(chassis_heading_rad)) { return; }
    float v_left = -right_mps;
    float c = cosf(chassis_heading_rad);
    float s = sinf(chassis_heading_rad);
    float dx = (c * forward_mps - s * v_left) * dt_s;
    float dy = (s * forward_mps + c * v_left) * dt_s;
    at.x_m += dx;
    at.y_m += dy;
    at.distance_m += hypotf(dx, dy);
}

void Autotune_GetRadarOdometry(float *x_m, float *y_m)
{
    if (x_m != NULL) { *x_m = at.x_m; }
    if (y_m != NULL) { *y_m = at.y_m; }
}

void Autotune_StepManeuver(uint32_t now_ms,
                           float yaw_world_rad,
                           autotune_cmd_out_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!at.active) {
        return;
    }

    if (!at.yaw_locked) {
        at.locked_world_yaw_rad = yaw_world_rad;
        at.yaw_locked = 1U;
    }

    float disp_m = hypotf(at.x_m - at.origin_x, at.y_m - at.origin_y);
    uint32_t el = now_ms - at.start_ms;
    uint32_t leg = at.leg_ms;
    float trans_rpm = g_autotune_params.max_translate_rpm;

    out->active = 1;
    out->spintop = at.spintop ? 1 : 0;
    out->target_world_yaw_rad = at.locked_world_yaw_rad;

    if (at.fence_braking || disp_m > at.fence_m) {
        if (!at.fence_braking) {
            at.fence_braking = 1U;
            at.brake_start_ms = now_ms;
            at.spintop = 0U;
        }
        out->spintop = 0;
        if (now_ms - at.brake_start_ms >= 320U) {
            Autotune_Abort();
            out->active = 0;
        } else {
            out->braking = 1;
        }
        return;
    }

    if (at.maneuver_type == AT_MANEUVER_STRAIGHT_ROUNDTRIP ||
        at.maneuver_type == AT_MANEUVER_STRAFE_ROUNDTRIP ||
        at.maneuver_type == AT_MANEUVER_TURN_ROUNDTRIP) {
        uint32_t t0 = 120U;
        uint32_t t1 = t0 + leg;
        uint32_t t2 = t1 + 180U;
        uint32_t t3 = t2 + leg;
        if (el >= t3 + 260U) {
            Autotune_Abort();
            out->active = 0;
        } else if (el < t0 || (el >= t1 && el < t2) || el >= t3) {
            out->braking = 1;
        } else {
            float rpm = el < t1 ? trans_rpm : -trans_rpm;
            if (at.maneuver_type == AT_MANEUVER_STRAIGHT_ROUNDTRIP) { out->vx_world_rpm = at.vx_norm * rpm; }
            else if (at.maneuver_type == AT_MANEUVER_STRAFE_ROUNDTRIP) { out->vy_world_rpm = at.vy_norm * rpm; }
            else { out->wz_rpm = at.wz_norm * rpm; }
        }
    } else if (at.maneuver_type == AT_MANEUVER_SPINTOP_ROUNDTRIP) {
        uint32_t t0 = 350U;        /* 原地小陀螺起转 */
        uint32_t t1 = t0 + leg;    /* 小陀螺前进 */
        uint32_t t2 = t1 + 140U;   /* 原地小陀螺换向 */
        uint32_t t3 = t2 + leg;    /* 小陀螺后退归位 */
        uint32_t t4 = t3 + 320U;   /* 制动停稳 */
        if (el < t0) {
            out->spintop = 1;
        } else if (el < t1) {
            out->spintop = 1;
            out->vx_world_rpm = at.vx_norm * trans_rpm;
        } else if (el < t2) {
            out->spintop = 1;
        } else if (el < t3) {
            out->spintop = 1;
            out->vx_world_rpm = -at.vx_norm * trans_rpm;
        } else if (el < t4) {
            out->spintop = 0;
            out->braking = 1;
        } else {
            Autotune_Abort();
            out->active = 0;
        }
    } else if (at.maneuver_type == AT_MANEUVER_PULSE) {
        uint32_t t0 = 120U;
        uint32_t t1 = t0 + leg;
        uint32_t t2 = t1 + 260U;
        if (el < t0) {
            out->braking = 1;
        } else if (el < t1) {
            out->vx_world_rpm = at.vx_norm * trans_rpm;
            out->vy_world_rpm = at.vy_norm * trans_rpm;
            out->wz_rpm       = at.wz_norm * trans_rpm;
        } else if (el < t2) {
            out->braking = 1;
        } else {
            Autotune_Abort();
            out->active = 0;
        }
    } else {
        Autotune_Abort();
        out->active = 0;
    }
}

static uint8_t cause_code(const char *reason)
{
    if (reason == NULL) { return UINT8_MAX; }
    for (unsigned i = 0; i < sizeof(v4_causes) / sizeof(v4_causes[0]); ++i) {
        if (strcmp(reason, v4_causes[i]) == 0) { return (uint8_t)i; }
    }
    return UINT8_MAX;
}

int Autotune_IsV4Due(const UART_HandleTypeDef *huart10, uint32_t now_ms)
{
    return huart10->gState == HAL_UART_STATE_READY && at.report_period_ms &&
           now_ms - at.last_tx_ms >= at.report_period_ms;
}

void Autotune_MaybeSendV4(UART_HandleTypeDef *huart10, const autotune_telemetry_in_t *in)
{
    if (!Autotune_IsV4Due(huart10, in->now_ms)) { return; }
    uint32_t period_ms = at.report_period_ms;
    if (at.tx_seq) {
        g_v4_details.system.uart_missed += (in->now_ms - at.last_tx_ms) / period_ms - 1U;
    }
    at.last_tx_ms = in->now_ms;
    at.tx_seq++;

    v4_telemetry_frame_t *mf = &uart10_dma.main;
    memset(mf, 0, sizeof(*mf));
    mf->magic   = AUTOTUNE_MAGIC;
    mf->ver     = AUTOTUNE_VERSION_V4;
    mf->size    = AUTOTUNE_FRAME_SIZE_V4;
    mf->seq     = at.tx_seq;
    mf->tick_ms = in->now_ms;

    for (unsigned i = 0; i < 4U; ++i) {
        mf->wheels[i].target_wheel_rpm = in->wheel_target_rotor_rpm[i] / AT_GEAR_RATIO;
        mf->wheels[i].actual_wheel_rpm = (float)in->wheel_actual_rotor_rpm[i] / AT_GEAR_RATIO;
        mf->wheels[i].rotor_rpm        = in->wheel_actual_rotor_rpm[i];
        mf->wheels[i].cmd_current      = in->wheel_cmd_current[i];
        mf->wheels[i].torque_current   = in->wheel_torque_current[i];
        mf->wheels[i].angle            = in->wheel_angle[i];
        mf->wheels[i].temp             = in->wheel_temp[i];
        mf->wheels[i].online           = in->wheel_online[i];
    }

    mf->gx           = in->imu_gyro_dps[0];
    mf->gy           = in->imu_gyro_dps[1];
    mf->gz           = in->imu_gyro_dps[2];
    mf->ax           = in->imu_accel_mps2[0];
    mf->ay           = in->imu_accel_mps2[1];
    mf->az           = in->imu_accel_mps2[2];
    mf->yaw_deg      = in->imu_yaw_deg;
    mf->yaw_rate_dps = in->imu_yaw_rate_dps;
    mf->imu_temp     = in->imu_temp;
    mf->imu_samples  = in->imu_samples;
    mf->imu_errors   = in->imu_errors;
    mf->imu_online   = in->imu_online;
    mf->imu_cal      = in->imu_cal;

    mf->yaw_rel_rad    = in->yaw_rel_rad;
    mf->yaw_pos_rad    = in->yaw_rel_rad;
    mf->yaw_vel_rads   = in->yaw_vel_rads;
    mf->yaw_torque_nm  = in->yaw_torque_nm;
    mf->yaw_target_rad = in->yaw_target_rad;
    mf->yaw_trate      = in->yaw_world_ref;
    mf->yaw_rrate      = in->yaw_ref_rads;
    mf->mos_temp       = in->yaw_mos_temp;
    mf->coil_temp      = in->yaw_coil_temp;
    mf->fault_mask     = in->yaw_fault_mask;
    mf->ctrl_state     = in->yaw_phase;
    mf->yaw_world_rad  = in->yaw_world_rad;
    mf->motor_state    = in->yaw_motor_state;
    mf->yaw_enabled    = in->yaw_enabled;
    mf->yaw_online     = in->yaw_online;
    mf->pos_valid      = in->yaw_online;

    for (unsigned i = 0; i < 5U; ++i) {
        mf->rc_ch[i] = in->rc.channel[i];
    }
    mf->rc_frames = in->rc.frame_count;
    mf->rc_inv    = in->rc.invalid_frame_count;
    mf->rc_uerr   = in->rc.uart_error_count;
    /* 遥测按左、右拨杆顺序上报 */
    mf->rc_sw0    = in->rc.switch_position[RC_DBUS_SW_LEFT_INDEX];
    mf->rc_sw1    = in->rc.switch_position[RC_DBUS_SW_RIGHT_INDEX];
    mf->rc_online = in->rc.online;

    mf->forward_mps            = in->forward_mps;
    mf->right_mps              = in->right_mps;
    mf->x_m                    = at.x_m;
    mf->y_m                    = at.y_m;
    mf->chassis_heading_rad    = in->chassis_heading_rad;
    mf->distance_m             = at.distance_m;
    mf->speed_scale            = in->speed_scale;
    mf->heading_error_deg      = in->heading_error_deg;
    mf->heading_correction_rpm = in->heading_correction_rpm;
    mf->active_mask            = at.active ? 1U : 0U;
    mf->chassis_mode           = in->robot_mode_code;

    v4_diagnostics_t *d = &mf->diag;
    d->diag_magic         = V4_DIAG_MAGIC;
    d->diag_version       = V4_DIAG_VERSION;
    d->chassis_state      = in->chassis_state;
    d->mode_full          = in->mode_full;
    d->yaw_phase          = in->yaw_phase;
    d->pitch_online       = g_gimbal_diag.pitch_online;
    d->pitch_phase        = g_gimbal_diag.pitch_phase;
    d->pitch_state        = g_gimbal_diag.pitch_motor_state;
    d->radar_mode         = g_radar_state.active_mode;
    d->radar_flags        = g_radar_state.status_flags;
    d->stop_ok            = g_radar_state.stop_handshake_ok;
    d->radar_faults       = g_radar_state.faults;
    d->radar_seq          = g_radar_state.echo_seq;
    d->radar_ttl_ms       = (uint8_t)g_radar_state.active_ttl_ms;
    d->radar_age_ms       = feedback_age_ms(in->now_ms, g_radar_state.last_rx_ms, g_radar_state.rx_frames != 0U);
    d->yaw_age_ms         = feedback_age_ms(in->now_ms, in->yaw_status_ms, in->yaw_status_seen);
    d->pitch_age_ms       = feedback_age_ms(in->now_ms, g_gimbal_diag.pitch_last_status_ms,
                                            g_gimbal_diag.pitch_rx_frames != 0U);
    d->pitch_min_cdeg     = (int16_t)roundf(g_gimbal_cfg.pitch_min_deg * 100.0f);
    d->pitch_max_cdeg     = (int16_t)roundf(g_gimbal_cfg.pitch_max_deg * 100.0f);
    d->yaw_ref_rads       = in->yaw_ref_rads;
    d->yaw_cmd_nm         = in->yaw_cmd_nm;
    d->pitch_ref_rads     = g_gimbal_diag.pitch_vel_ref;
    d->pitch_vel_rads     = g_gimbal_cfg.pitch_motor_sign * g_gimbal_diag.pitch_motor_vel;
    d->pitch_torque_nm    = g_gimbal_diag.pitch_motor_torque;
    d->yaw_motion_ff_nm   = g_gimbal_diag.yaw_motion_ff_nm;
    d->pitch_motion_ff_nm = g_gimbal_diag.pitch_motion_ff_nm;
    d->pitch_gravity_nm   = g_gimbal_diag.pitch_gravity_nm;
    d->yaw_accel_ref      = g_gimbal_diag.yaw_accel_ref;
    d->pitch_accel_ref    = g_gimbal_diag.pitch_accel_ref;

    mf->world_pitch_rad  = in->world_pitch_rad;
    mf->enc_pitch_rad    = in->enc_pitch_rad;
    mf->target_pitch_rad = in->target_pitch_rad;
    mf->world_roll_rad   = in->world_roll_rad;
    mf->vis_yaw          = in->vis_yaw;
    mf->vis_pitch        = in->vis_pitch;
    mf->vis_dist         = in->vis_dist;
    mf->vis_rx           = in->vis_rx;
    mf->vis_tx           = in->vis_tx;
    mf->pitch_cmd        = in->pitch_cmd;
    mf->vis_crc          = in->vis_crc;
    mf->vis_on           = in->vis_on;
    mf->vis_trk          = in->vis_trk;
    mf->vis_act          = in->vis_act;
    mf->report_rate_hz   = at.report_rate_hz;
    mf->rx_cmd_count     = at.rx_cmd_count;
    mf->last_rx_seq      = at.last_rx_seq;
    mf->robot_mode       = in->robot_mode_code;

    mf->crc16 = crc16_mcrf4xx((const uint8_t *)mf, sizeof(*mf) - 2U);

    /* 固定 100 Hz 批次：先发 4 帧 64 B 短帧，紧跟 1 帧 372 B 主帧 */
    for (unsigned n = 0U; n < V4_DETAIL_MAX_BATCH; ++n) {
        v4_detail_frame_t *packet = &uart10_dma.extra[n];
        packet->magic = AUTOTUNE_MAGIC;
        packet->version = V4_DETAIL_VERSION;
        packet->size = sizeof(*packet);
        packet->seq = at.tx_seq;
        packet->tick_ms = in->now_ms;
        packet->topic = at.next_topic;
        at.next_topic = (uint8_t)((at.next_topic + 1U) % V4_TOPIC_COUNT);
        v4_details_t *x = &g_v4_details;
        switch (packet->topic) {
        case V4_BUS:
            for (unsigned i = 0; i < 2; ++i) {
                FDCAN_HandleTypeDef *can = i ? &hfdcan2 : &hfdcan1;
                uint32_t psr = can->Instance->PSR;
                uint32_t ecr = can->Instance->ECR;
                x->bus[i].tec = (uint8_t)(ecr & FDCAN_ECR_TEC);
                x->bus[i].rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
                x->bus[i].flags = (uint8_t)(((psr & FDCAN_PSR_BO) ? 1U : 0U) |
                                             ((psr & FDCAN_PSR_EP) ? 2U : 0U) |
                                             ((psr & FDCAN_PSR_EW) ? 4U : 0U) |
                                             ((can->Instance->CCCR & FDCAN_CCCR_INIT) ? 8U : 0U));
                x->bus[i].fill = (uint8_t)(HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0) +
                                  (i ? 0U : HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO1)));
            }
            break;
        case V4_PITCH:
            x->pitch.checked = g_gimbal_diag.pitch_checked;
            x->pitch.output = g_gimbal_cfg.pitch_output_enable;
            x->pitch.rx_frames = g_gimbal_diag.pitch_rx_frames;
            x->pitch.bad_frames = g_gimbal_diag.pitch_bad_frames;
            x->pitch.tx_errors = g_gimbal_diag.pitch_tx_errors;
            x->pitch.pmax = g_gimbal_diag.pitch_pmax;
            x->pitch.vmax = g_gimbal_diag.pitch_vmax;
            x->pitch.tmax = g_gimbal_diag.pitch_tmax;
            x->pitch.enc_raw = g_gimbal_diag.pitch_enc_raw_rad;
            x->pitch.integral = g_gimbal_diag.pitch_integral;
            break;
        case V4_FRICTION:
            for (unsigned i = 0; i < 2; ++i) {
                v4_friction_t *m = &x->friction[i];
                m->angle = g_friction_diag.angle[i];
                m->rpm = g_friction_diag.rpm[i];
                m->current = V4_FRICTION_CURRENT_UNKNOWN;
                m->cmd = g_friction_diag.cmd[i];
                m->temp = V4_FRICTION_TEMP_UNKNOWN;
                m->online = g_friction_diag.online[i];
                m->rx_frames = g_friction_diag.rx_frames[i];
                m->age_ms = feedback_age_ms(in->now_ms, g_friction_diag.last_rx_ms[i], m->rx_frames != 0U);
                m->target_rpm = g_friction_diag.target_rpm[i];
                m->rpm_lpf = g_friction_diag.rpm_lpf[i];
            }
            break;
        case V4_SYSTEM:
            x->system.chassis_fault = cause_code(in->chassis_fault);
            x->system.yaw_stop = cause_code(in->yaw_stop);
            x->system.usb_ready = (uint8_t)(hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED);
            x->system.yaw_stab = g_gimbal_cfg.yaw_world_stab_enable;
            x->system.maneuver = at.active ? at.maneuver_type : AT_MANEUVER_STOP;
            break;
        case V4_HI91:
            for (unsigned i = 0; i < 3; ++i) x->hi91.lin_acc[i] = ext_imu_state.lin_acc_mps2[i];
            for (unsigned i = 0; i < 2; ++i) x->hi91.horizontal[i] = ext_imu_state.lin_acc_horiz[i];
            for (unsigned i = 0; i < 4; ++i) x->hi91.quat[i] = ext_imu_state.quat[i];
            x->hi91.roll_deg = ext_imu_state.raw_roll_deg;
            x->hi91.pitch_deg = ext_imu_state.raw_pitch_deg;
            x->hi91.rx_bytes = ext_imu_state.rx_bytes;
            break;
        case V4_ATTITUDE:
            for (unsigned i = 0; i < 3; ++i) {
                x->attitude.accel_g[i] = ext_imu_state.gimbal_acc_g[i];
                x->attitude.gyro_dps[i] = ext_imu_state.gimbal_gyro_dps[i];
            }
            x->attitude.pitch_rate = ext_imu_state.pitch_rate_dps;
            x->attitude.roll_rate = ext_imu_state.roll_rate_dps;
            x->attitude.pitch_acc = atan2f(x->attitude.accel_g[0],
                hypotf(x->attitude.accel_g[1], x->attitude.accel_g[2])) * 57.295779513f;
            x->attitude.fused_yaw = in->imu_yaw_deg;
            x->attitude.fused_rate = in->imu_yaw_rate_dps;
            break;
        case V4_LINKS:
            x->links.radar_rx = g_radar_state.rx_frames;
            x->links.radar_rejects = g_radar_state.rx_rejects;
            x->links.radar_tx83 = g_radar_state.tx_odom_frames;
            x->links.radar_tx84 = g_radar_state.tx_yaw_frames;
            x->links.vis_overflow = g_vision_state.rx_overflow_bytes;
            x->links.vis_yaw_ff = g_vision_state.yaw_vel_ff_rads;
            x->links.vis_pitch_ff = g_vision_state.pitch_vel_ff_rads;
            x->links.rc_last_error = in->rc.last_uart_error;
            x->links.rc_restarts = in->rc.restart_error_count;
            x->links.rc_age_ms = feedback_age_ms(in->now_ms, in->rc.last_frame_ms, in->rc.frame_count != 0U);
            x->links.rc_rx_size = in->rc.last_rx_size;
            x->links.vis_bad = g_vision_state.rx_bad_frames;
            x->links.vis_age_ms = feedback_age_ms(in->now_ms, g_vision_state.last_rx_ms, in->vis_rx != 0U);
            x->links.vis_seq = g_vision_state.last_rx_seq;
            x->links.vis_crc_ok = g_vision_state.crc_selftest_ok;
            x->links.vis_active = g_vision_state.active_tracking;
            x->links.radar_robot_mode = g_radar_state.proto_robot_mode;
            break;
        case V4_NAV:
            x->nav.radar_vx = g_radar_state.vx_gimbal_mps;
            x->nav.radar_vy = g_radar_state.vy_gimbal_mps;
            x->nav.radar_wz = g_radar_state.chassis_rate_rads;
            x->nav.radar_patrol = g_radar_state.patrol_rate_rads;
            x->nav.imu_baud = ext_imu_state.baud_rate;
            x->nav.imu_hz = ext_imu_state.startup_rate_hz;
            x->nav.imu_age_ms = feedback_age_ms(in->now_ms, ext_imu_state.last_sample_ms, in->imu_samples != 0U);
            x->nav.imu_config = (uint8_t)ext_imu_state.config_status;
            x->nav.nav_gear = g_radar_state.in_radar_gear;
            x->nav.indep_spin = g_radar_state.indep_spin;
            break;
        case V4_MECHANISM:
            x->mechanism.ramp = g_friction_diag.ramp_rpm;
            x->mechanism.integral[0] = g_friction_diag.integral[0];
            x->mechanism.integral[1] = g_friction_diag.integral[1];
            x->mechanism.tx_errors = g_friction_diag.tx_errors;
            x->mechanism.ready_since_ms = g_friction_diag.ready_since_ms;
            x->mechanism.fault = cause_code(g_friction_diag.fault);
            x->mechanism.enabled = g_friction_cfg.enable;
            x->mechanism.spinning = g_friction_diag.spinning;
            x->mechanism.ready = g_friction_diag.ready_to_fire;
            x->mechanism.interlock = g_friction_cfg.feeder_interlock;
            x->mechanism.feed_fault = cause_code(in->feed_fault);
            x->mechanism.configured_rpm = g_friction_cfg.target_rpm;
            x->mechanism.ready_ratio = g_friction_cfg.ready_ratio;
            x->mechanism.ready_hold_ms = g_friction_cfg.ready_hold_ms;
            break;
        case V4_TUNING:
            x->tuning.wheel_kp = g_autotune_params.wheel_kp;
            x->tuning.wheel_ki = g_autotune_params.wheel_ki;
            x->tuning.wheel_kd = g_autotune_params.wheel_kd;
            x->tuning.wheel_ff_current = g_autotune_params.wheel_ff_current;
            x->tuning.wheel_max_current = g_autotune_params.wheel_max_current;
            x->tuning.heading_kp = g_autotune_params.heading_kp;
            x->tuning.heading_kd = g_autotune_params.heading_kd;
            x->tuning.spintop_lead_s = g_autotune_params.spintop_lead_s;
            x->tuning.max_wheel_rpm = g_autotune_params.max_wheel_rpm;
            x->tuning.max_translate_rpm = g_autotune_params.max_translate_rpm;
            x->tuning.spintop_base_rpm = g_autotune_params.spintop_target_rads / AT_K_YAW_RADPS;
            x->tuning.spintop_target_rads = g_autotune_params.spintop_target_rads;
            break;
        case V4_GAINS:
            x->gains.wheel_mit_kp = g_autotune_params.wheel_mit_kp;
            x->gains.wheel_mit_kd = g_autotune_params.wheel_mit_kd;
            x->gains.yaw_mit_kd = g_autotune_params.yaw_mit_kd;
            x->gains.imu_yaw_kp = g_gimbal_cfg.yaw_world_kp;
            x->gains.imu_yaw_ki = g_autotune_params.imu_yaw_ki;
            x->gains.imu_yaw_kd = g_autotune_params.imu_yaw_kd;
            x->gains.yaw_world_kp = g_gimbal_cfg.yaw_world_kp;
            x->gains.yaw_chassis_ff_gain = g_gimbal_cfg.yaw_chassis_ff_gain;
            x->gains.yaw_inertia = g_gimbal_cfg.yaw_inertia_kgm2;
            x->gains.yaw_friction = g_gimbal_cfg.yaw_friction_nm;
            x->gains.yaw_viscous = g_gimbal_cfg.yaw_viscous_nms;
            x->gains.yaw_sign = 1.0f;
            break;
        case V4_AXIS:
            x->axis.pitch_kp = g_gimbal_cfg.pitch_ang_kp;
            x->axis.pitch_vel_kp = g_gimbal_cfg.pitch_vel_kp;
            x->axis.pitch_vel_ki = g_gimbal_cfg.pitch_vel_ki;
            x->axis.pitch_imax = g_gimbal_cfg.pitch_vel_imax;
            x->axis.pitch_mit_kd = g_gimbal_cfg.pitch_mit_kd;
            x->axis.pitch_limit = g_gimbal_cfg.pitch_torque_max;
            x->axis.pitch_gravity = g_gimbal_cfg.pitch_gravity_ff;
            x->axis.pitch_phase = g_gimbal_cfg.pitch_gravity_phase;
            x->axis.pitch_inertia = g_gimbal_cfg.pitch_inertia_kgm2;
            x->axis.pitch_friction = g_gimbal_cfg.pitch_friction_nm;
            x->axis.pitch_viscous = g_gimbal_cfg.pitch_viscous_nms;
            x->axis.pitch_zero = g_gimbal_cfg.pitch_enc_zero_rad;
            break;
        default:
            break;
        }
        memcpy(packet->payload, (const uint8_t *)x + packet->topic * V4_DETAIL_BYTES, V4_DETAIL_BYTES);
        packet->crc16 = crc16_mcrf4xx((const uint8_t *)packet, offsetof(v4_detail_frame_t, crc16));
    }
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanDCache_by_Addr((uint32_t *)(void *)&uart10_dma, sizeof(uart10_dma));
    }
    if (HAL_UART_Transmit_DMA(huart10, (uint8_t *)&uart10_dma, (uint16_t)sizeof(uart10_dma)) != HAL_OK) {
        ++g_v4_details.system.uart_tx_errors;
    }
}
