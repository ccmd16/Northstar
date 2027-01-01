#include "feeder_ctrl.h"
#include "friction_ctrl.h"
#include "telemetry_details.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

feeder_state_t g_feeder;

static float feeder_clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void feeder_send_cmd(FDCAN_HandleTypeDef *can1, uint32_t now_ms, int cmd)
{
    static const FDCAN_TxHeaderTypeDef tx5 = {
        .Identifier  = FEEDER_CAN_TX_ID,
        .IdType      = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength  = FDCAN_DLC_BYTES_8,
        .FDFormat    = FDCAN_CLASSIC_CAN
    };

    if (can1->Instance->TXBRP & FEEDER_TX_BUFFER) {
        if ((now_ms - g_feeder.sent_ms) >= 10U) {
            HAL_FDCAN_AbortTxRequest(can1, FEEDER_TX_BUFFER);
            ++g_v4_details.bus[0].tx_errors;
        }
        return;
    }

    uint8_t data[8] = {(uint8_t)((uint16_t)(int16_t)cmd >> 8U), (uint8_t)(int16_t)cmd, 0U, 0U, 0U, 0U, 0U, 0U};
    g_feeder.sent_ms = now_ms;
    if (HAL_FDCAN_AddMessageToTxBuffer(can1, &tx5, data, FEEDER_TX_BUFFER) == HAL_OK &&
        HAL_FDCAN_EnableTxBufferRequest(can1, FEEDER_TX_BUFFER) == HAL_OK) {
        ++g_v4_details.bus[0].tx_count;
        g_feeder.cmd = cmd;
        if (cmd > g_feeder.peak_cmd) { g_feeder.peak_cmd = cmd; }
    } else {
        ++g_v4_details.bus[0].tx_errors;
    }
}

void Feeder_Init(void)
{
    memset(&g_feeder, 0, sizeof(g_feeder));
    g_feeder.fault = "NONE";
    g_feeder.ready = 1U;
}

void Feeder_OnCanRx(const uint8_t data[8], uint32_t now_ms)
{
    if (data[0] >= 32U) {
        ++g_v4_details.bus[0].rx_errors;
        ++g_feeder.bad;
        return;
    }

    int angle = ((int)data[0] << 8) | data[1];
    int delta = angle - g_feeder.angle;
    if (delta > 4096)  { delta -= FEEDER_COUNTS; }
    if (delta < -4096) { delta += FEEDER_COUNTS; }

    g_feeder.rpm     = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);
    g_feeder.current = (int16_t)(((uint16_t)data[4] << 8U) | data[5]);

    if (!g_feeder.frames || (now_ms - g_feeder.last_ms) >= FEEDER_TIMEOUT_MS) {
        g_feeder.filtered = (float)g_feeder.rpm;
    } else {
        g_feeder.position = (int32_t)((uint32_t)g_feeder.position + (uint32_t)delta);
        g_feeder.filtered += 0.20f * ((float)g_feeder.rpm - g_feeder.filtered);
    }

    g_feeder.angle   = angle;
    g_feeder.last_ms = now_ms;
    ++g_feeder.frames;
}

void Feeder_Update(FDCAN_HandleTypeDef *can1,
                   uint32_t now_ms,
                   robot_mode_t rmode,
                   int chassis_drive_ok,
                   int pitch_running,
                   int vision_tracking,
                   int bus_off)
{
    const int   rotor_rpm      = 12000; /* 标称供弹频率 20 Hz */
    const int   cap_cmd        = 8000;
    const int   rev_rpm        = -1200;
    const int   rev_limit      = -3500;
    const int   rev_counts     = 2 * FEEDER_COUNTS;
    const float kp_fwd         = 2.70f;
    const float ki_fwd         = 44.0f;
    const float kp_rev         = 2.70f;
    const float ki_rev         = 20.0f;
    const float feed_ff        = 240.0f;

    int online    = (g_feeder.frames != 0U && (now_ms - g_feeder.last_ms) < FEEDER_TIMEOUT_MS);
    int fire_mode = robot_mode_is_fire(rmode);
    int select    = fire_mode && (rmode == ROBOT_MODE_MANUAL_FEED || vision_tracking) &&
                    pitch_running && Friction_IsReadyToFire();
#ifdef MC02_GIMBAL_CALIBRATION
    select = 0;
#endif
    int want_feed = !bus_off && online && chassis_drive_ok && select;

    g_feeder.last_select = select;
    g_feeder.last_goal   = want_feed ? rotor_rpm : 0;
    g_feeder.ready       = (uint8_t)(online && !bus_off);

    if (!want_feed) {
        if (!fire_mode) {
            g_feeder.retries = 0U;
        }
        g_feeder.goal     = 0;
        g_feeder.target   = 0;
        g_feeder.integral = 0.0f;
        g_feeder.recovery = FEED_NORMAL;
        g_feeder.starting = 0U;
        g_feeder.braking  = 0U;
        g_feeder.fault    = bus_off ? "CAN" : ((!online && g_feeder.frames) ? "RX" : "NONE");

        if (!bus_off && (g_feeder.cmd != 0 || (online && (now_ms - g_feeder.sent_ms) >= 20U))) {
            feeder_send_cmd(can1, now_ms, 0);
        }
        return;
    }

    uint32_t dt_ms = now_ms - g_feeder.sent_ms;
    if (g_feeder.goal && dt_ms < FEEDER_CONTROL_MS) {
        return;
    }
    float dt_s = (dt_ms == 0U || dt_ms > 20U) ? ((float)FEEDER_CONTROL_MS * 0.001f) : ((float)dt_ms * 0.001f);

    if (!g_feeder.goal) {
        /* 支持带余速无缝续发，不再因 MOVING 拒启 */
        g_feeder.goal            = rotor_rpm;
        g_feeder.target          = (g_feeder.filtered > 0.0f) ? (int)g_feeder.filtered : 0;
        g_feeder.integral        = 0.0f;
        g_feeder.recovery        = FEED_NORMAL;
        g_feeder.start_ms        = now_ms;
        g_feeder.progress_ms     = now_ms;
        g_feeder.normal_since_ms = now_ms;
        g_feeder.window_pos      = g_feeder.position;
        g_feeder.fault           = "NONE";
    }

    int cmd = 0;
    if (g_feeder.recovery == FEED_NORMAL) {
        /* 280 ms 软启斜坡至 12000 RPM */
        int step = (int)roundf((float)rotor_rpm * (dt_s / 0.280f));
        if (step < 1) { step = 1; }
        g_feeder.target += step;
        if (g_feeder.target > rotor_rpm) { g_feeder.target = rotor_rpm; }

        float err = (float)g_feeder.target - g_feeder.filtered;
        float ff  = feed_ff * fminf(1.0f, (float)g_feeder.target / 120.0f);
        float p   = ff + kp_fwd * err;
        if ((p + g_feeder.integral < (float)cap_cmd && err > 0.0f) ||
            (p + g_feeder.integral > 0.0f && err < 0.0f)) {
            g_feeder.integral = feeder_clampf(g_feeder.integral + ki_fwd * err * dt_s, 0.0f, (float)cap_cmd);
        }
        int raw = (int)roundf(p + g_feeder.integral);
        int hi  = g_feeder.cmd + (int)(150.0f * dt_s * 1000.0f);
        if (hi > cap_cmd) { hi = cap_cmd; }
        if (raw < 0)      { raw = 0; }
        if (raw > hi)     { raw = hi; }
        cmd = raw;

        /* 单套清晰堵转检测：位移持续有进展则刷新进度计时，持续堵转 140 ms 立即反转退弹 */
        int32_t travel = (int32_t)((uint32_t)g_feeder.position - (uint32_t)g_feeder.window_pos);
        if (travel >= (FEEDER_COUNTS / 16) && g_feeder.filtered >= 600.0f) {
            g_feeder.progress_ms = now_ms;
            g_feeder.window_pos  = g_feeder.position;
        }
        if (g_feeder.filtered >= 0.7f * (float)rotor_rpm) {
            if ((now_ms - g_feeder.normal_since_ms) >= 1000U) {
                g_feeder.retries = 0U;
                g_feeder.fault   = "NONE";
            }
        } else {
            g_feeder.normal_since_ms = now_ms;
        }

        if ((now_ms - g_feeder.start_ms) >= 120U &&
            (now_ms - g_feeder.progress_ms) >= 140U &&
            cmd >= 3500) {
            g_feeder.recovery    = FEED_REVERSING;
            g_feeder.start_ms    = now_ms;
            g_feeder.reverse_pos = g_feeder.position;
            g_feeder.integral    = 0.0f;
            g_feeder.target      = rev_rpm;
            g_feeder.fault       = "STALL";
            if (g_feeder.retries < 255U) { ++g_feeder.retries; }
            cmd = 0;
        }
    } else if (g_feeder.recovery == FEED_REVERSING) {
        int32_t reversed = (int32_t)((uint32_t)g_feeder.reverse_pos - (uint32_t)g_feeder.position);
        if (reversed >= rev_counts || (now_ms - g_feeder.start_ms) >= 250U) {
            /* 退弹完成：若连续多次未退动，则短暂休眠 300 ms 降热后自动重试，永不永久锁死 */
            g_feeder.integral = 0.0f;
            g_feeder.start_ms = now_ms;
            if (reversed < (FEEDER_COUNTS / 4) && g_feeder.retries >= 3U) {
                g_feeder.recovery = FEED_WAIT_FORWARD;
            } else {
                g_feeder.recovery        = FEED_NORMAL;
                g_feeder.target          = 0;
                g_feeder.progress_ms     = now_ms;
                g_feeder.normal_since_ms = now_ms;
                g_feeder.window_pos      = g_feeder.position;
            }
            cmd = 0;
        } else {
            g_feeder.target = rev_rpm;
            float err = (float)(rev_rpm - g_feeder.rpm);
            float p   = kp_rev * err - feed_ff;
            if (err > 0.0f || p + g_feeder.integral > (float)rev_limit) {
                g_feeder.integral = feeder_clampf(g_feeder.integral + ki_rev * err * dt_s,
                                                  0.6f * (float)rev_limit, 0.0f);
            }
            cmd = (int)roundf(feeder_clampf(p + g_feeder.integral, (float)rev_limit, 0.0f));
        }
    } else {
        /* FEED_WAIT_FORWARD: 持续卡阻降热休眠 300 ms 后自动重试供弹 */
        g_feeder.target = 0;
        cmd = 0;
        if ((now_ms - g_feeder.start_ms) >= 300U) {
            g_feeder.recovery        = FEED_NORMAL;
            g_feeder.target          = 0;
            g_feeder.start_ms        = now_ms;
            g_feeder.progress_ms     = now_ms;
            g_feeder.normal_since_ms = now_ms;
            g_feeder.window_pos      = g_feeder.position;
        }
    }

    feeder_send_cmd(can1, now_ms, cmd);
}
