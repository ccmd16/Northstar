#include "radar_comm.h"
#include "vision_comm.h"
#include "main.h"

#include <math.h>
#include <string.h>

#pragma pack(push, 1)
typedef struct {
    uint8_t  sof;               /* 0xA5 */
    uint8_t  cmd_id;            /* 0x03 */
    uint8_t  len;               /* 20 */
    uint8_t  seq;
    uint8_t  version;           /* 2 */
    uint8_t  flags;             /* bit0=enable, bit1=indep_spin */
    uint8_t  mode;              /* 0=STOP, 1=HOLD, 2=PATROL, 3=TRACKING(reject) */
    uint8_t  ttl_ms;            /* 0=stop, max 200 */
    float    vx_gimbal_mps;
    float    vy_gimbal_mps;
    float    chassis_rate_rads;
    float    patrol_rate_rads;
    uint16_t crc16;
} radar_rx_ctrl_frame_t;

typedef struct {
    uint8_t  sof;               /* 0xA5 */
    uint8_t  cmd_id;            /* 0x83 */
    uint8_t  len;               /* 34 */
    uint8_t  seq;
    uint32_t mcu_time_ms;
    float    vx_mps;
    float    vy_mps;
    float    wz_rads;
    float    odom_x_m;
    float    odom_y_m;
    float    chassis_yaw_rad;
    float    gimbal_rel_yaw_rad;
    uint8_t  robot_mode;
    uint8_t  status_flags;
    uint16_t crc16;
} radar_tx_odom_frame_t;

typedef struct {
    uint8_t  sof;               /* 0xA5 */
    uint8_t  cmd_id;            /* 0x84 */
    uint8_t  len;               /* 26 */
    uint8_t  seq;
    uint8_t  version;           /* 2 */
    uint8_t  caps;              /* 0x0F */
    uint8_t  mode;              /* 0..3 */
    uint8_t  echo_seq;
    uint32_t mcu_time_us;
    float    theta_rel;
    float    omega_rel;
    float    gimbal_w;
    float    chassis_w;
    uint16_t faults;
    uint16_t crc16;
} radar_tx_yaw_frame_t;
#pragma pack(pop)

_Static_assert(sizeof(radar_rx_ctrl_frame_t) == RADAR_RX_FRAME_SIZE, "0x03 must be 26 bytes");
_Static_assert(sizeof(radar_tx_odom_frame_t) == RADAR_TX_ODOM_FRAME_SIZE, "0x83 must be 40 bytes");
_Static_assert(sizeof(radar_tx_yaw_frame_t) == RADAR_TX_YAW_FRAME_SIZE, "0x84 must be 32 bytes");

volatile radar_state_t g_radar_state;

static radar_telemetry_in_t latest_in;
static uint8_t  tx_seq_83 = 0U;
static uint8_t  tx_seq_84 = 0U;
static uint32_t last_odom_ms_sent = 0U;
static uint32_t staged_odom_ms;
static uint8_t  has_sent_odom = 0U;

static uint16_t latest_hw_faults = 0U;

/* 1 MHz 单调微秒时钟 (基于 SysTick + HAL_GetTick，脱离调试器独立运行、永不停摆) */
static uint32_t last_us_out = 0U;

static float wrap_pi_r(float a)
{
    const float pi = 3.14159265359f;
    const float two_pi = 6.28318530718f;
    if (!isfinite(a)) { return 0.0f; }
    while (a > pi)  { a -= two_pi; }
    while (a < -pi) { a += two_pi; }
    return a;
}

static void clear_motion_targets(void)
{
    g_radar_state.hold_latch_req    = 0U;
    g_radar_state.active_mode       = RADAR_MODE_STOP;
    g_radar_state.indep_spin        = 0U;
    g_radar_state.vx_gimbal_mps     = 0.0f;
    g_radar_state.vy_gimbal_mps     = 0.0f;
    g_radar_state.chassis_rate_rads = 0.0f;
    g_radar_state.patrol_rate_rads  = 0.0f;
}

void Radar_Init(void)
{
    memset((void *)&g_radar_state, 0, sizeof(g_radar_state));
    memset(&latest_in, 0, sizeof(latest_in));
    tx_seq_83 = 0U;
    tx_seq_84 = 0U;
    last_odom_ms_sent = 0U;
    staged_odom_ms = 0U;
    has_sent_odom = 0U;
    latest_hw_faults = 0U;

    last_us_out = HAL_GetTick() * 1000U;
}

uint32_t Radar_GetTimeUs(void)
{
    uint32_t load = SysTick->LOAD + 1U;
    uint32_t ms1, ms2, val, pend;
    do {
        ms1 = HAL_GetTick();
        val = SysTick->VAL;
        pend = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
        ms2 = HAL_GetTick();
    } while (ms1 != ms2);
    /*计数器已重装且毫秒中断尚未执行*/
    if (pend && val > load / 2U) { ++ms1; }
    uint32_t sub_us = (load > 0U)
        ? (uint32_t)(((uint64_t)(load - 1U - val) * 1000ULL) / (uint64_t)load)
        : 0U;
    if (sub_us > 999U) { sub_us = 999U; }
    uint32_t us = ms1 * 1000U + sub_us;
    if ((int32_t)(us - last_us_out) > 0) {
        last_us_out = us;
    }
    return last_us_out;
}

void Radar_OnRxFrame(const uint8_t *raw_frame, size_t frame_len, uint32_t now_ms)
{
    radar_rx_ctrl_frame_t cmd;
    int bad = raw_frame == NULL || frame_len != sizeof(cmd);
    if (!bad) {
        memcpy(&cmd, raw_frame, sizeof(cmd));
        bad = cmd.version != RADAR_PROTO_VERSION ||
              (cmd.flags & ~(RADAR_FLAG_ENABLE | RADAR_FLAG_INDEP_SPIN)) ||
              cmd.mode > RADAR_MODE_TRACKING ||
              ((cmd.flags & RADAR_FLAG_ENABLE) && (cmd.mode == RADAR_MODE_TRACKING || cmd.mode == RADAR_MODE_STOP)) ||
              !isfinite(cmd.vx_gimbal_mps) || !isfinite(cmd.vy_gimbal_mps) ||
              !isfinite(cmd.chassis_rate_rads) || !isfinite(cmd.patrol_rate_rads);
    }
    if (bad) {
        g_radar_state.rx_rejects++;
        return;
    }

    g_radar_state.rx_frames++;
    g_radar_state.echo_seq = cmd.seq;
    uint16_t ttl = cmd.ttl_ms > RADAR_MAX_TTL_MS ? RADAR_MAX_TTL_MS : cmd.ttl_ms;

    if ((cmd.flags & RADAR_FLAG_ENABLE) == 0U || cmd.mode == RADAR_MODE_STOP || cmd.ttl_ms == 0U) {
        clear_motion_targets();
        g_radar_state.last_rx_ms    = now_ms;
        g_radar_state.active_ttl_ms = (cmd.mode == RADAR_MODE_STOP) ? ttl : 0U;
        return;
    }

    if (!g_radar_state.in_radar_gear || latest_hw_faults) {
        clear_motion_targets();
        return;
    }

    uint8_t prev_mode = g_radar_state.active_mode;

    g_radar_state.last_rx_ms        = now_ms;
    g_radar_state.active_ttl_ms     = ttl;
    g_radar_state.active_mode       = cmd.mode;
    g_radar_state.indep_spin        = (cmd.flags & RADAR_FLAG_INDEP_SPIN) ? 1U : 0U;
    g_radar_state.vx_gimbal_mps     = fminf(5.0f, fmaxf(-5.0f, cmd.vx_gimbal_mps));
    g_radar_state.vy_gimbal_mps     = fminf(5.0f, fmaxf(-5.0f, cmd.vy_gimbal_mps));
    g_radar_state.chassis_rate_rads = g_radar_state.indep_spin ?
        fminf(15.0f, fmaxf(-15.0f, cmd.chassis_rate_rads)) : 0.0f;
    g_radar_state.patrol_rate_rads  = cmd.mode == RADAR_MODE_PATROL ?
        fminf(15.0f, fmaxf(-15.0f, cmd.patrol_rate_rads)) : 0.0f;

    /* 进入 HOLD 模式边沿：触发锁一次当前世界航向 */
    if (cmd.mode == RADAR_MODE_HOLD && prev_mode != RADAR_MODE_HOLD) {
        g_radar_state.hold_latch_req = 1U;
    }
}

void Radar_SyncGearAndHw(const radar_telemetry_in_t *in)
{
    latest_in = *in;

    uint16_t hw = RADAR_FAULT_NONE;
    if (!in->imu_ok)                  { hw |= RADAR_FAULT_IMU; }
    if (!in->can_ok)                  { hw |= RADAR_FAULT_CAN; }
    if (!in->rc_ok)                   { hw |= RADAR_FAULT_RC; }
    if (in->rmode == ROBOT_MODE_SAFE) { hw |= RADAR_FAULT_ESTOP; }
    if (!in->encoder_ok)              { hw |= RADAR_FAULT_ENCODER; }
    if (in->limit_or_overtemp)        { hw |= RADAR_FAULT_LIMIT_TEMP; }
    latest_hw_faults = hw;

    uint8_t in_radar = (uint8_t)(in->chassis_ready_drive && robot_mode_is_radar(in->rmode));
    g_radar_state.in_radar_gear     = in_radar;
    g_radar_state.faults            = hw;
    g_radar_state.stop_handshake_ok = (uint8_t)(in_radar && !hw);
    if (!in_radar || hw) {
        clear_motion_targets();
    }
}

void Radar_FinalizeStatus(void)
{
    const radar_telemetry_in_t *in = &latest_in;
    uint8_t in_radar = g_radar_state.in_radar_gear;
    uint16_t faults  = latest_hw_faults;

    /* TTL 超时立即归零速度目标，但不锁死握手，收到下一条合法控制帧自动恢复 */
    if (in_radar && !faults && g_radar_state.active_mode != RADAR_MODE_STOP &&
        (in->now_ms - g_radar_state.last_rx_ms) > g_radar_state.active_ttl_ms) {
        clear_motion_targets();
    }
    g_radar_state.faults            = faults;
    g_radar_state.stop_handshake_ok = (uint8_t)(in_radar && !faults);
    if (!in_radar || faults) {
        clear_motion_targets();
    }

    uint8_t rcode = RADAR_RMODE_STANDBY;
    if (in->rmode == ROBOT_MODE_SAFE) {
        rcode = RADAR_RMODE_ESTOP;
    } else if (!in->chassis_ready_drive) {
        rcode = RADAR_RMODE_STANDBY;
    } else {
        switch (in->rmode) {
        case ROBOT_MODE_NORMAL:
        case ROBOT_MODE_MANUAL_FRIC:
        case ROBOT_MODE_MANUAL_FEED:  rcode = RADAR_RMODE_MANUAL;    break;
        case ROBOT_MODE_SPINTOP:      rcode = RADAR_RMODE_SPINTOP;   break;
        case ROBOT_MODE_TRACK_FIRE:
        case ROBOT_MODE_NORMAL_TRACK: rcode = RADAR_RMODE_VISION;    break;
        case ROBOT_MODE_RADAR_DRIVE:  rcode = RADAR_RMODE_RADAR_NAV; break;
        default:                      rcode = RADAR_RMODE_ESTOP;     break;
        }
    }
    g_radar_state.proto_robot_mode = rcode;

    uint8_t st = 0U;
    if (in_radar)               { st |= RADAR_ST_NAV_GEAR; }
    if (Radar_IsMotionActive()) {
        st |= RADAR_ST_ACTIVE;
        if (g_radar_state.indep_spin) { st |= RADAR_ST_CHASSIS_SPIN; }
    }
    if (in->imu_ok)             { st |= RADAR_ST_IMU_OK; }
    if (in->can_ok)             { st |= RADAR_ST_CAN_OK; }
    if (in->rc_ok)              { st |= RADAR_ST_RC_OK; }
    g_radar_state.status_flags = st;
}

void Radar_Update(const radar_telemetry_in_t *in)
{
    Radar_SyncGearAndHw(in);
    Radar_FinalizeStatus();
}

size_t Radar_BuildTx83(uint8_t *out_buf, size_t cap)
{
    if (out_buf == NULL || cap < sizeof(radar_tx_odom_frame_t)) {
        return 0U;
    }
    uint32_t ms = latest_in.now_ms;
    if (has_sent_odom && (int32_t)(ms - last_odom_ms_sent) <= 0) {
        ms = last_odom_ms_sent + 1U;
    }
    staged_odom_ms = ms;

    radar_tx_odom_frame_t f;
    f.sof                = VISION_SOF;
    f.cmd_id             = RADAR_CMD_TX_ODOM;
    f.len                = RADAR_TX_ODOM_PAYLOAD_LEN;
    f.seq                = tx_seq_83;
    f.mcu_time_ms        = ms;
    f.vx_mps             = latest_in.vx_chassis_mps;
    f.vy_mps             = latest_in.vy_chassis_mps;
    f.wz_rads            = latest_in.wz_chassis_rads;
    f.odom_x_m           = latest_in.odom_x_m;
    f.odom_y_m           = latest_in.odom_y_m;
    f.chassis_yaw_rad    = wrap_pi_r(latest_in.chassis_yaw_rad);
    f.gimbal_rel_yaw_rad = wrap_pi_r(latest_in.gimbal_rel_yaw_rad);
    f.robot_mode         = g_radar_state.proto_robot_mode;
    f.status_flags       = g_radar_state.status_flags;
    f.crc16              = Vision_Crc16CcittFalse((const uint8_t *)&f, sizeof(f) - 2U);

    memcpy(out_buf, &f, sizeof(f));
    return sizeof(f);
}

size_t Radar_BuildTx84(uint8_t *out_buf, size_t cap)
{
    if (out_buf == NULL || cap < sizeof(radar_tx_yaw_frame_t)) {
        return 0U;
    }
    radar_tx_yaw_frame_t f;
    f.sof         = VISION_SOF;
    f.cmd_id      = RADAR_CMD_TX_YAW_FB;
    f.len         = RADAR_TX_YAW_PAYLOAD_LEN;
    f.seq         = tx_seq_84;
    f.version     = RADAR_PROTO_VERSION;
    f.caps        = RADAR_CAPS_FIXED;
    f.mode        = Radar_IsMotionActive() ? g_radar_state.active_mode : RADAR_MODE_STOP;
    f.echo_seq    = g_radar_state.echo_seq;
    f.mcu_time_us = Radar_GetTimeUs();
    f.theta_rel   = wrap_pi_r(latest_in.gimbal_rel_yaw_rad);
    f.omega_rel   = latest_in.gimbal_rel_vel_rads;
    f.gimbal_w    = latest_in.gimbal_world_w_rads;
    f.chassis_w   = latest_in.chassis_world_w_rads;
    f.faults      = g_radar_state.faults;
    f.crc16       = Vision_Crc16CcittFalse((const uint8_t *)&f, sizeof(f) - 2U);

    memcpy(out_buf, &f, sizeof(f));
    return sizeof(f);
}

void Radar_CommitTx(uint8_t sent_83, uint8_t sent_84)
{
    if (sent_83) {
        ++tx_seq_83;
        last_odom_ms_sent = staged_odom_ms;
        has_sent_odom = 1U;
        ++g_radar_state.tx_odom_frames;
    }
    if (sent_84) {
        ++tx_seq_84;
        ++g_radar_state.tx_yaw_frames;
    }
}
