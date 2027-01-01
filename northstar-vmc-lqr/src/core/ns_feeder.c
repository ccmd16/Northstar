#include "northstar/ns_feeder.h"

#include <math.h>
#include <string.h>

static float feeder_clampf(float v, float lo, float hi) {
    if (!isfinite(v)) return 0.0f;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void encode_feeder_0x1ff_id7(int16_t cmd, ns_can_frame_t *out) {
    memset(out, 0, sizeof(*out));
    out->can_id  = NS_FEEDER_CAN_TX_ID;
    out->dlc     = 8U;
    /* ID 5 = [0..1], ID 6 = [2..3], ID 7 = [4..5], ID 8 = [6..7] */
    out->data[4] = (uint8_t)((uint16_t)cmd >> 8U);
    out->data[5] = (uint8_t)((uint16_t)cmd & 0xFFU);
}

void ns_feeder_init(ns_feeder_t *f) {
    if (f == NULL) return;
    memset(f, 0, sizeof(*f));
}

bool ns_feeder_on_can_rx(ns_feeder_t *f, const uint8_t data[8], uint32_t now_ms) {
    int32_t angle;
    int32_t delta;
    if (f == NULL || data == NULL) return false;
    if (data[0] >= 32U) {
        f->bad++;
        return false;
    }

    angle = ((int32_t)data[0] << 8) | (int32_t)data[1];
    delta = angle - f->angle;
    if (delta >  4096) delta -= NS_FEEDER_COUNTS;
    if (delta < -4096) delta += NS_FEEDER_COUNTS;

    f->rpm     = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);
    f->current = (int16_t)(((uint16_t)data[4] << 8U) | data[5]);

    if (f->frames == 0U || (now_ms - f->last_ms) >= NS_FEEDER_TIMEOUT_MS) {
        f->filtered = (float)f->rpm;
    } else {
        f->position = (int32_t)((uint32_t)f->position + (uint32_t)delta);
        f->filtered += 0.20f * ((float)f->rpm - f->filtered);
    }

    f->angle   = angle;
    f->last_ms = now_ms;
    f->frames++;
    f->online  = true;
    return true;
}

bool ns_feeder_step(ns_feeder_t *f,
                    const ns_feeder_in_t *in,
                    ns_can_frame_t *out_tx) {
    const int32_t rotor_rpm  = 12000; /* 20 Hz nominal */
    const int32_t cap_cmd    = 8000;
    const int32_t rev_rpm    = -1200;
    const int32_t rev_limit  = -3500;
    const int32_t rev_counts = 2 * NS_FEEDER_COUNTS;
    const float   kp_fwd     = 2.70f;
    const float   ki_fwd     = 44.0f;
    const float   kp_rev     = 2.70f;
    const float   ki_rev     = 20.0f;
    const float   feed_ff    = 240.0f;

    bool online;
    bool fire_mode;
    bool select;
    bool want_feed;
    uint32_t dt_ms;
    float dt_s;
    int32_t cmd = 0;

    if (f == NULL || in == NULL || out_tx == NULL) {
        return false;
    }

    online = (f->frames != 0U && (in->now_ms - f->last_ms) < NS_FEEDER_TIMEOUT_MS);
    f->online = online;

    fire_mode = (in->robot_mode == NS_RMODE_TRACK_FIRE || in->robot_mode == NS_RMODE_MANUAL_FEED);
    select = fire_mode &&
             (in->robot_mode == NS_RMODE_MANUAL_FEED || in->vision_tracking) &&
             in->upper_online &&
             in->yaw_running &&
             in->pitch_running &&
             in->fric_ready_to_fire;
    want_feed = !in->bus_off && online && in->allow_enable && select;
    f->feeding = want_feed;

    if (!want_feed) {
        if (!fire_mode) {
            f->retries = 0U;
            f->stall_flag = false;
        }
        f->goal     = 0;
        f->target   = 0;
        f->integral = 0.0f;
        f->recovery = NS_FEED_NORMAL;

        if (!in->bus_off && (f->cmd != 0 || (online && (in->now_ms - f->sent_ms) >= 20U))) {
            f->cmd     = 0;
            f->sent_ms = in->now_ms;
            encode_feeder_0x1ff_id7(0, out_tx);
            return true;
        }
        return false;
    }

    dt_ms = in->now_ms - f->sent_ms;
    if (f->goal != 0 && dt_ms < NS_FEEDER_CONTROL_MS) {
        return false;
    }
    dt_s = (dt_ms == 0U || dt_ms > 20U) ? ((float)NS_FEEDER_CONTROL_MS * 0.001f)
                                        : ((float)dt_ms * 0.001f);

    if (f->goal == 0) {
        f->goal            = rotor_rpm;
        f->target          = (f->filtered > 0.0f) ? (int32_t)f->filtered : 0;
        f->integral        = 0.0f;
        f->recovery        = NS_FEED_NORMAL;
        f->start_ms        = in->now_ms;
        f->progress_ms     = in->now_ms;
        f->normal_since_ms = in->now_ms;
        f->window_pos      = f->position;
        f->stall_flag      = false;
    }

    if (f->recovery == NS_FEED_NORMAL) {
        int32_t step = (int32_t)lroundf((float)rotor_rpm * (dt_s / 0.280f));
        if (step < 1) step = 1;
        f->target += step;
        if (f->target > rotor_rpm) f->target = rotor_rpm;

        float err = (float)f->target - f->filtered;
        float ff  = feed_ff * fminf(1.0f, (float)f->target / 120.0f);
        float p   = ff + kp_fwd * err;
        if ((p + f->integral < (float)cap_cmd && err > 0.0f) ||
            (p + f->integral > 0.0f && err < 0.0f)) {
            f->integral = feeder_clampf(f->integral + ki_fwd * err * dt_s, 0.0f, (float)cap_cmd);
        }
        int32_t raw = (int32_t)lroundf(p + f->integral);
        int32_t hi  = (int32_t)f->cmd + (int32_t)(150.0f * dt_s * 1000.0f);
        if (hi > cap_cmd) hi = cap_cmd;
        if (raw < 0)      raw = 0;
        if (raw > hi)     raw = hi;
        cmd = raw;

        int32_t travel = (int32_t)((uint32_t)f->position - (uint32_t)f->window_pos);
        if (travel >= (NS_FEEDER_COUNTS / 16) && f->filtered >= 600.0f) {
            f->progress_ms = in->now_ms;
            f->window_pos  = f->position;
        }
        if (f->filtered >= 0.7f * (float)rotor_rpm) {
            if ((in->now_ms - f->normal_since_ms) >= 1000U) {
                f->retries    = 0U;
                f->stall_flag = false;
            }
        } else {
            f->normal_since_ms = in->now_ms;
        }

        if ((in->now_ms - f->start_ms) >= 120U &&
            (in->now_ms - f->progress_ms) >= 140U &&
            cmd >= 3500) {
            f->recovery    = NS_FEED_REVERSING;
            f->start_ms    = in->now_ms;
            f->reverse_pos = f->position;
            f->integral    = 0.0f;
            f->target      = rev_rpm;
            f->stall_flag  = true;
            if (f->retries < 255U) f->retries++;
            cmd = 0;
        }
    } else if (f->recovery == NS_FEED_REVERSING) {
        int32_t reversed = (int32_t)((uint32_t)f->reverse_pos - (uint32_t)f->position);
        if (reversed >= rev_counts || (in->now_ms - f->start_ms) >= 250U) {
            f->integral = 0.0f;
            f->start_ms = in->now_ms;
            if (reversed < (NS_FEEDER_COUNTS / 4) && f->retries >= 3U) {
                f->recovery = NS_FEED_WAIT_FORWARD;
            } else {
                f->recovery        = NS_FEED_NORMAL;
                f->target          = 0;
                f->progress_ms     = in->now_ms;
                f->normal_since_ms = in->now_ms;
                f->window_pos      = f->position;
            }
            cmd = 0;
        } else {
            f->target = rev_rpm;
            float err = (float)(rev_rpm - (int32_t)f->rpm);
            float p   = kp_rev * err - feed_ff;
            if (err > 0.0f || p + f->integral > (float)rev_limit) {
                f->integral = feeder_clampf(f->integral + ki_rev * err * dt_s,
                                            0.6f * (float)rev_limit, 0.0f);
            }
            cmd = (int32_t)lroundf(feeder_clampf(p + f->integral, (float)rev_limit, 0.0f));
        }
    } else {
        /* NS_FEED_WAIT_FORWARD: 300 ms thermal cooldown before retry */
        f->target = 0;
        cmd = 0;
        if ((in->now_ms - f->start_ms) >= 300U) {
            f->recovery        = NS_FEED_NORMAL;
            f->target          = 0;
            f->start_ms        = in->now_ms;
            f->progress_ms     = in->now_ms;
            f->normal_since_ms = in->now_ms;
            f->window_pos      = f->position;
        }
    }

    if (cmd >  10000) cmd =  10000;
    if (cmd < -10000) cmd = -10000;
    f->cmd     = (int16_t)cmd;
    f->sent_ms = in->now_ms;
    encode_feeder_0x1ff_id7((int16_t)cmd, out_tx);
    return true;
}
