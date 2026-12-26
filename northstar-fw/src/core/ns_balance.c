#include "northstar/ns_balance.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_protocol.h"

#include <math.h>
#include <string.h>

/* Protocol and timing limits use the units in their names. */
enum {
    RC_MIN = 172,
    RC_CENTER = 992,
    RC_MAX = 1811,
    MASTER_LOW_MAX = 430,
    MASTER_HIGH_MIN = 1500,
    WHEEL_LOW_MAX = 1200,
    WHEEL_HIGH_MIN = 1550,
    CHANNEL_TIMEOUT_MS = 120,
    LINK_STATS_TIMEOUT_MS = 1000,
    ENABLE_RETRY_US = 10000,
    ENABLE_TIMEOUT_US = 120000,
    CONTROL_GAP_US = 30000,
    ALL_HIPS = 0x0F
};

static double ns_clamp(double x, double lo, double hi) {
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

void ns_balance_params_init_default(ns_balance_params_t *p) {
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));

    /* 2026-12-22 bench calibration defaults */
    p->hip_zero_320_rad[0] = -1.431487; /* J3 left front */
    p->hip_zero_320_rad[1] = 1.155299;  /* J4 left rear */
    p->hip_zero_320_rad[2] = -0.463302; /* J5 right front */
    p->hip_zero_320_rad[3] = 1.706912;  /* J6 right rear */

    p->hip_fb_sign[0] = +1;
    p->hip_cmd_sign[0] = +1;
    p->hip_fb_sign[1] = +1;
    p->hip_cmd_sign[1] = +1;
    p->hip_fb_sign[2] = -1;
    p->hip_cmd_sign[2] = -1;
    p->hip_fb_sign[3] = -1;
    p->hip_cmd_sign[3] = -1;

    p->wheel_fb_sign[0] = -1;
    p->wheel_cmd_sign[0] = -1; /* W1 left */
    p->wheel_fb_sign[1] = +1;
    p->wheel_cmd_sign[1] = +1; /* W2 right */

    p->wheel_gear_ratio = 268.0 / 17.0;
    p->wheel_radius_m = 0.050;
    p->wheel_kt_nm_per_a = (0.3 / (3591.0 / 187.0)) * (268.0 / 17.0);

    /* Low stance (140 mm) with nominal 7 degree rearward swing. */
    p->hip_stand_target_sw_deg[0] = -104.95; /* J3 left front  */
    p->hip_stand_target_sw_deg[1] = -27.64;  /* J4 left rear   */
    p->hip_stand_target_sw_deg[2] = -103.86; /* J5 right front */
    p->hip_stand_target_sw_deg[3] = -27.67;  /* J6 right rear  */

    /* Reported best stationary gains. Motion profile is blended in ns_wheel_step. */
    p->hip_kp = 120.0;
    p->hip_kd = 3.2;
    p->hip_max_torque_nm = 14.0;
    p->hip_ramp_ms = 1200U;
    p->leg_rate_per_s = 0.14; /* preserve observed rate, plus 80 ms easing */
    p->track_m = 0.4686;      /* nominal URDF wheel centre distance */
    p->lqr_k_theta_nm_per_rad = 11.50;
    p->lqr_k_dtheta_nm_per_rads = 1.35;
    p->lqr_k_vel_nm_per_mps = 2.80;
    p->lqr_k_pos_nm_per_m = 0.90;
    p->yaw_damping_nm_per_rads = 1.05;
    p->pitch_zero_trim_rad = -0.0050;
    p->wheel_max_current_a = 6.5;

    p->axis_test_wheel_amps = 1.5;
    p->axis_test_hip_torque_nm = 1.8;
    p->axis_test_duration_ms = 400U;

    p->max_tilt_deg = 22.0; /* Catches real fall/tip-over before dragging wheels */
    p->imu_timeout_ms = 30U;
    p->wheel_timeout_ms = 30U;
    p->hip_timeout_ms = 60U;
    p->hip_overtemp_c = 85;
    p->wheel_overtemp_c = 100;
}

void ns_balance_state_init(ns_balance_state_t *st) {
    if (st == NULL) {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->active_mode = NS_RUN_MODE_PREVIEW;
}

static uint32_t ns_check_hard_safety(const ns_balance_params_t *p, const ns_diag_context_t *diag,
                                     const ns_imu_sample_t *imu, ns_run_mode_t target_mode,
                                     uint64_t now_us) {
    uint32_t mask = NS_LOCK_NONE;
    uint32_t i;

    /* 1. IMU check (required for BALANCE, reported in PREVIEW) */
    if (imu == NULL || !imu->valid || now_us < imu->timestamp_us ||
        (now_us >= imu->timestamp_us &&
         (now_us - imu->timestamp_us) > ((uint64_t)p->imu_timeout_ms * 1000ULL))) {
        mask |= NS_LOCK_IMU_STALE;
    } else {
        double tilt_deg = fabs((imu->pitch_rad - p->pitch_zero_trim_rad) * NS_RAD_TO_DEG);
        double roll_deg = fabs(imu->roll_rad * NS_RAD_TO_DEG);
        if (tilt_deg > p->max_tilt_deg || roll_deg > p->max_tilt_deg) {
            mask |= NS_LOCK_TILT_EXCEEDED;
        }
    }

    /* 2. Wheel feedback freshness, overspeed & temperature */
    for (i = 0U; i < 2U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[i];
        if (!cd->seen_valid_state || now_us < cd->last_rx_ts_us ||
            (now_us >= cd->last_rx_ts_us &&
             (now_us - cd->last_rx_ts_us) > ((uint64_t)p->wheel_timeout_ms * 1000ULL))) {
            mask |= NS_LOCK_WHEEL_STALE;
        } else {
            if (cd->last_c620.temperature_c >= p->wheel_overtemp_c) {
                mask |= NS_LOCK_OVERTEMP;
            }
            if (cd->last_c620.rotor_rpm > 7000 || cd->last_c620.rotor_rpm < -7000) {
                mask |= NS_LOCK_OVERSPEED;
            }
        }
    }

    /* 3. Hip feedback freshness, fault code & temperature */
    for (i = 0U; i < 4U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
        if (!cd->seen_valid_state || now_us < cd->last_rx_ts_us ||
            (now_us >= cd->last_rx_ts_us &&
             (now_us - cd->last_rx_ts_us) > ((uint64_t)p->hip_timeout_ms * 1000ULL))) {
            mask |= NS_LOCK_HIP_STALE;
        } else {
            if (ns_damiao_is_fault_state_code(cd->last_damiao.state_code)) {
                mask |= NS_LOCK_MOTOR_FAULT;
            }
            if (cd->last_damiao.mos_temp_c >= p->hip_overtemp_c ||
                cd->last_damiao.rotor_temp_c >= p->hip_overtemp_c) {
                mask |= NS_LOCK_OVERTEMP;
            }
        }
    }

    /* Preview reports the full mask. Commissioning modes have narrower feedback requirements. */
    if (target_mode == NS_RUN_MODE_AXIS_VERIFY) {
        /* ns_axis also checks freshness of the selected motor. */
        mask &= (NS_LOCK_MOTOR_FAULT | NS_LOCK_OVERTEMP);
    } else if (target_mode == NS_RUN_MODE_HIP_HOLD) {
        /* Wheel and IMU readiness is evaluated before wheel engagement. */
        mask &= (NS_LOCK_HIP_STALE | NS_LOCK_MOTOR_FAULT | NS_LOCK_OVERTEMP);
    }
    return mask;
}

static double ns_approach(double value, double target, double step) {
    return value + ns_clamp(target - value, -step, step);
}

static double ns_stick(uint16_t u) {
    double s = ns_clamp(((int)u - RC_CENTER) / (double)(RC_MAX - RC_CENTER), -1.0, 1.0);
    if (fabs(s) <= 0.06)
        return 0.0;
    return (s > 0.0 ? (s - 0.06) : (s + 0.06)) / 0.94;
}

void ns_balance_remote(ns_balance_rc_t *rc, uint32_t now_ms, bool stop, ns_balance_request_t *req) {
    const uint16_t master = rc->ch[10], wheel = rc->ch[4];
    const bool fresh = rc->valid && now_ms - rc->last_ch_ms <= CHANNEL_TIMEOUT_MS &&
                       (!rc->lq_seen || (rc->lq > 0U && now_ms - rc->last_lq_ms <= LINK_STATS_TIMEOUT_MS));
    memset(req, 0, sizeof(*req));
    if (stop || !fresh || master < RC_MIN || master > RC_MAX) {
        rc->arm_low_seen = rc->wheel_low_seen = false;
        return;
    }
    if (master <= MASTER_LOW_MAX) {
        rc->arm_low_seen = true;
        rc->wheel_low_seen = false;
        req->reset_fault = true;
        return;
    }
    if (!rc->arm_low_seen || master < MASTER_HIGH_MIN) {
        rc->wheel_low_seen = false;
        return;
    }
    req->cmd_leg_u = ns_clamp(((double)RC_MAX - rc->ch[6]) / (RC_MAX - RC_MIN), 0.0, 1.0);
    req->cmd_vel_mps = 1.50 * ns_stick(rc->ch[1]);
    req->cmd_yaw_rads = -2.40 * ns_stick(rc->ch[0]);
    req->requested_mode = NS_RUN_MODE_HIP_HOLD;
    if (wheel >= RC_MIN && wheel <= WHEEL_LOW_MAX) {
        rc->wheel_low_seen = true;
    } else if (wheel >= WHEEL_HIGH_MIN && wheel <= RC_MAX && rc->wheel_low_seen) {
        req->requested_mode = NS_RUN_MODE_BALANCE;
    } else {
        rc->wheel_low_seen = false;
    }
}

void ns_balance_force_stop(ns_balance_state_t *st, ns_balance_output_t *out, uint32_t reason) {
    st->fault_latched = true;
    st->latched_mask |= reason;
    st->active_mode = out->active_mode = NS_RUN_MODE_PREVIEW;
    out->lock_reason_mask = st->latched_mask | NS_LOCK_FAULT_LATCHED;
    for (unsigned i = 0; i < 4; ++i) {
        out->hip_should_enable[i] = out->hip_send_enable[i] = false;
        out->hip_cmd_kp[i] = out->hip_cmd_kd[i] = out->hip_cmd_tff_nm[i] = 0.0;
    }
    for (unsigned i = 0; i < 2; ++i) {
        out->wheel_out_amps[i] = 0.0;
        out->wheel_c620_raw_cmd[i] = 0;
    }
}

static double ns_smoothstep(double u) {
    u = ns_clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

/* Monotone Hermite interpolation. Equal left/right slope at the measured middle knot. */
static double ns_curve(double low, double mid, double high, double u) {
    double a = mid - low, b = high - mid;
    double slope = a * b > 0.0 ? 2.0 * a * b / (a + b) : 0.0;
    double t = u <= 0.5 ? 2.0 * u : 2.0 * u - 1.0;
    double x = u <= 0.5 ? low : mid;
    double d = u <= 0.5 ? a : b;
    double m0 = u <= 0.5 ? a : slope, m1 = u <= 0.5 ? slope : b;
    return x + t * (m0 + t * (3.0 * d - 2.0 * m0 - m1 + t * (m0 + m1 - 2.0 * d)));
}

static const double k_mid[4] = {-87.49, -51.22, -86.95, -51.23};
/* Keep the previously used angular endpoint. Approx. 275 mm by calibration, not measured. */
static const double k_high[4] = {-79.50, -61.50, -79.50, -61.50};
static const double k_bias_low[4] = {6.5003, -7.0776, 6.5045, -7.0811};
static const double k_bias_mid[4] = {4.65, -5.10, 4.65, -5.10};
static const double k_bias_high[4] = {0.8, -0.8, 0.8, -0.8};

/* Estimate extension from the differential angles, independent of common leg swing. */
static double ns_extension(const double q[4]) {
    return 0.5 * ((q[0] - q[1]) + (q[2] - q[3]));
}

static double ns_start_u(const ns_balance_params_t *p, const double q[4]) {
    double d = ns_extension(q), lo = ns_extension(p->hip_stand_target_sw_deg);
    double mid = ns_extension(k_mid), high = ns_extension(k_high);
    if (d <= lo)
        return 0.0;
    if (d >= high)
        return 1.0;
    return d <= mid ? 0.5 * (d - lo) / (mid - lo) : 0.5 + 0.5 * (d - mid) / (high - mid);
}

/* Include the PD terms from the internal MIT servo in the sampled soft budget.
 * Reserve encoding headroom (P16, V12, gains12, T12). Feedback is in motor coordinates.
 * A drive-side current limit is still required for motion between two CAN samples. */
static void ns_mit_budget(const ns_balance_params_t *p, const ns_damiao_feedback_t *fb,
                          ns_balance_output_t *o, unsigned i) {
    double pos = o->hip_preview_raw_pos_rad[i] - fb->position_rad;
    double demand = fabs(o->hip_cmd_kp[i] * pos) + fabs(o->hip_cmd_kd[i] * fb->velocity_rad_s) +
                    fabs(o->hip_cmd_tff_nm[i]);
    double budget = p->hip_max_torque_nm - 0.35;
    if (demand > budget) {
        double ratio = budget / demand;
        o->hip_cmd_kp[i] *= ratio;
        o->hip_cmd_kd[i] *= ratio;
        o->hip_cmd_tff_nm[i] *= ratio;
        o->torque_limited_mask |= (uint8_t)(1U << i);
    }
}

/* Never declare an enable successful merely because a frame was queued. */
static uint32_t ns_enable_hips(ns_balance_state_t *s, const ns_diag_context_t *d, uint8_t wanted,
                               uint64_t now, ns_balance_output_t *o) {
    bool pulse = now >= s->enable_retry_us;
    if (pulse)
        s->enable_retry_us = now + ENABLE_RETRY_US;
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        if (!(wanted & bit))
            continue;
        const ns_channel_diag_t *c = &d->channels[NS_CH_J3 + i];
        if (c->last_rx_ts_us > s->hip_enter_us && (o->enabled_mask & bit)) {
            s->ack_mask |= bit;
        } else if (s->ack_mask & bit) {
            return NS_LOCK_HIP_ENABLE;
        }
        o->hip_should_enable[i] = true;
        o->hip_send_enable[i] = pulse && !(s->ack_mask & bit);
    }
    if (s->ack_mask != wanted) {
        for (unsigned i = 0; i < 4; ++i)
            o->hip_target_sw_deg[i] = o->hip_meas_sw_deg[i];
        o->wait_mask |= NS_WAIT_ENABLE;
        if (now - s->hip_enter_us >= ENABLE_TIMEOUT_US)
            return NS_LOCK_HIP_ENABLE;
    } else if (!s->hips_ready) {
        s->hips_ready = true;
        s->hip_ramp_us = now;
        for (unsigned i = 0; i < 4; ++i)
            s->hip_ramp_start_sw_deg[i] = o->hip_meas_sw_deg[i];
    }
    return 0U;
}

/* Independent clocks: enabling the wheels cannot complete or restart the leg trajectory. */
static uint32_t ns_pose_step(ns_balance_state_t *s, const ns_balance_params_t *p,
                             const ns_diag_context_t *d, const ns_balance_request_t *r, double dt,
                             uint64_t now, ns_balance_output_t *o) {
    double elapsed = (double)(now - s->hip_ramp_us) * 0.001;
    double ramp = ns_smoothstep(elapsed / (double)p->hip_ramp_ms);
    double old = s->leg_u_filt;
    bool aligned = true;
    if (ramp < 1.0)
        o->wait_mask |= NS_WAIT_RAMP;
    /* Pause new extension if pitch recovery, wheel saturation or a lagging hip needs priority. */
    bool pause = fabs(o->pitch_deg) > 6.0 || fabs(o->pitch_rate_dps) > 30.0 || s->sat_time_s > 0.0;
    for (unsigned i = 0; i < 4; ++i) {
        double prev = ns_curve(p->hip_stand_target_sw_deg[i], k_mid[i], k_high[i], old);
        if (fabs(prev - o->hip_meas_sw_deg[i]) > 6.0)
            pause = true;
    }
    if (ramp >= 1.0 && !pause) {
        s->leg_slew_u =
            ns_approach(s->leg_slew_u, ns_clamp(r->cmd_leg_u, 0.0, 1.0), p->leg_rate_per_s * dt);
    } else {
        s->leg_slew_u = old;
    }
    s->leg_u_filt += dt / (0.080 + dt) * (s->leg_slew_u - old);
    s->leg_rate = (s->leg_u_filt - old) / dt;
    o->leg_u = s->leg_u_filt;
    for (unsigned i = 0; i < 4; ++i) {
        const ns_damiao_feedback_t *fb = &d->channels[NS_CH_J3 + i].last_damiao;
        double target = ns_curve(p->hip_stand_target_sw_deg[i], k_mid[i], k_high[i], o->leg_u);
        double q0 = s->hip_ramp_start_sw_deg[i];
        o->hip_target_sw_deg[i] = q0 + ramp * (target - q0);
        double err = o->hip_target_sw_deg[i] - o->hip_meas_sw_deg[i];
        double qraw = fb->position_rad + p->hip_cmd_sign[i] * err * NS_DEG_TO_RAD;
        if (fabs(qraw) > 12.5)
            return NS_LOCK_HIP_TRACK;
        o->hip_preview_raw_pos_rad[i] = qraw;
        if (fabs(err) > 5.0 || fabs(fb->velocity_rad_s) > 0.45)
            aligned = false;
        s->tracking_s[i] = fabs(err) > 10.0 ? s->tracking_s[i] + dt : 0.0;
        s->overload_s[i] = fabs(fb->torque_nm) > p->hip_max_torque_nm ? s->overload_s[i] + dt : 0.0;
        if (s->tracking_s[i] >= 0.18)
            return NS_LOCK_HIP_TRACK;
        if (s->overload_s[i] >= 0.040)
            return NS_LOCK_HIP_OVERLOAD;
    }
    s->settled_s = aligned && ramp >= 1.0 ? s->settled_s + dt : 0.0;
    if (s->settled_s < 0.080)
        o->wait_mask |= NS_WAIT_TRACK;
    return 0U;
}

static void ns_hip_outputs(ns_balance_state_t *s, const ns_balance_params_t *p, const ns_diag_context_t *d,
                           double dt, ns_balance_output_t *o) {
    const double target = s->active_mode == NS_RUN_MODE_BALANCE ? 1.0 : 0.35;
    /* Retain load across wheel handoff. Hard stop always bypasses this blend. */
    s->hip_ff = ns_approach(s->hip_ff, target, 1.625 * dt);
    for (unsigned i = 0; i < 4; ++i) {
        double bias = ns_curve(k_bias_low[i], k_bias_mid[i], k_bias_high[i], o->leg_u);
        o->hip_cmd_kp[i] = p->hip_kp * (1.0 - 0.25 * o->motion_mix);
        o->hip_cmd_kd[i] = p->hip_kd * (1.0 + 0.3125 * o->motion_mix);
        o->hip_cmd_tff_nm[i] = p->hip_cmd_sign[i] * s->hip_ff * bias;
        ns_mit_budget(p, &d->channels[NS_CH_J3 + i].last_damiao, o, i);
    }
}

static void ns_change_mode(ns_balance_state_t *s, ns_run_mode_t mode, uint64_t now) {
    if (s->active_mode == mode)
        return;
    s->active_mode = mode;
    s->mode_enter_us = now;
    s->vel_slew = s->yaw_slew = 0.0;
    s->wheel_pos_m = s->vel_ref_mps = s->yaw_ref_rads = 0.0;
    s->still_time_s = s->sat_time_s = s->online_trim_rad = 0.0;
}

static void ns_wheel_step(ns_balance_state_t *s, const ns_balance_params_t *p,
                          const ns_balance_request_t *r, double dt, double left, double right, double yaw,
                          ns_balance_output_t *o) {
    bool balancing = s->active_mode == NS_RUN_MODE_BALANCE;
    double u = s->leg_u_filt;
    double cap = 1.50 - 0.40 * u;
    double cmd = balancing ? ns_clamp(r->cmd_vel_mps, -cap, cap) : 0.0;
    double turn = balancing ? ns_clamp(r->cmd_yaw_rads, -2.40, 2.40) : 0.0;
    /* Smooth the slew-limited references, not the fast pitch feedback. */
    s->vel_slew = ns_approach(s->vel_slew, cmd, 1.35 * dt);
    s->yaw_slew = ns_approach(s->yaw_slew, turn, 4.8 * dt);
    s->vel_ref_mps += dt / (0.100 + dt) * (s->vel_slew - s->vel_ref_mps);
    s->yaw_ref_rads += dt / (0.060 + dt) * (s->yaw_slew - s->yaw_ref_rads);
    bool translating = fabs(cmd) > 0.001 || fabs(s->vel_ref_mps) > 0.001;
    bool turning = fabs(turn) > 0.001 || fabs(s->yaw_ref_rads) > 0.001;
    bool lifting = fabs(s->leg_rate) > 0.002;
    bool moving = translating || turning || lifting;
    /* Low-stance gains (11.5/1.35/2.80/0.90, 120/3.2) fade into the driving
     * calibration (10.5/1.35/2.40/0.85, 90/4.2). Do not switch on measured noise. */
    double target_mix = moving ? 1.0 : ns_smoothstep(u);
    s->motion_mix = ns_approach(s->motion_mix, target_mix, dt / (moving ? 0.30 : 0.60));
    double mix = ns_smoothstep(s->motion_mix);
    o->motion_mix = mix;
    double kth = p->lqr_k_theta_nm_per_rad * (1.0 - mix / 11.5) * (1.0 + 0.18 * u);
    double kv = p->lqr_k_vel_nm_per_mps * (1.0 - mix / 7.0);
    double kx = p->lqr_k_pos_nm_per_m * (1.0 - mix / 18.0);
    double kd = p->lqr_k_dtheta_nm_per_rads * (1.0 + 0.15 * u);
    if (balancing) {
        /* Do not accumulate travelled distance while braking or drive back to the
         * pre-drive position. Keep position feedback during slow height changes. */
        if (translating || fabs(s->pitch_rate_filt_rads) > 0.50)
            s->wheel_pos_m *= 0.040 / (0.040 + dt);
        else if (s->sat_time_s == 0.0)
            s->wheel_pos_m = ns_clamp(s->wheel_pos_m + o->wheel_vel_mps * dt, -0.35, 0.35);
        bool stationary = !moving && fabs(o->wheel_vel_mps) <= 0.06 && fabs(o->pitch_rate_dps) <= 6.8 &&
                          fabs(yaw) <= 0.20 && s->sat_time_s == 0.0;
        s->still_time_s = stationary ? s->still_time_s + dt : 0.0;
        if (s->still_time_s >= 0.40 && kth > 1.0) {
            double rate = ns_clamp(kx * s->wheel_pos_m / (kth * 3.0), -0.008, 0.008);
            s->online_trim_rad = ns_clamp(s->online_trim_rad - rate * dt, -0.0873, 0.0873);
        }
    }
    o->wheel_pos_m = s->wheel_pos_m;
    double rate = s->pitch_rate_filt_rads;
    double boost = 1.0 + 0.25 * ns_smoothstep((fabs(rate) - 0.35) / 0.65);
    double tau = kth * ns_clamp(o->pitch_deg * NS_DEG_TO_RAD, -0.16, 0.16) + kd * boost * rate +
                 kv * (o->wheel_vel_mps - s->vel_ref_mps) + kx * s->wheel_pos_m;
    double diff = (right - left) - s->yaw_ref_rads * p->track_m;
    double yaw_tau = p->yaw_damping_nm_per_rads * (s->yaw_ref_rads - yaw) - 2.20 * diff;
    double max_a = p->wheel_max_current_a;
    double common = tau / p->wheel_kt_nm_per_a;
    double steer = ns_clamp(yaw_tau / p->wheel_kt_nm_per_a, -0.55 * max_a, 0.55 * max_a);
    /* Allocate pitch current first, including while the startup envelope is ramping. */
    for (unsigned phase = 0; phase < 2; ++phase) {
        if (phase && !balancing)
            break;
        double limit = phase ? max_a * ns_clamp(o->mode_elapsed_ms / 350.0, 0.10, 1.0) : max_a;
        double base = ns_clamp(common, -limit, limit);
        double headroom = limit - fabs(base);
        double diff_a = ns_clamp(steer, -headroom, headroom);
        double *amps = phase ? o->wheel_out_amps : o->wheel_preview_amps;
        amps[0] = base - diff_a;
        amps[1] = base + diff_a;
    }
    if (balancing) {
        bool sat = fabs(o->wheel_out_amps[0]) >= 0.95 * max_a || fabs(o->wheel_out_amps[1]) >= 0.95 * max_a;
        s->sat_time_s = sat ? s->sat_time_s + dt : 0.0;
        if (s->sat_time_s >= 0.80)
            ns_balance_force_stop(s, o, NS_LOCK_SATURATION);
    }
}

static uint32_t ns_stance(ns_balance_state_t *s, const ns_balance_params_t *p, const ns_diag_context_t *d,
                          const ns_imu_sample_t *imu, const ns_balance_request_t *r, uint64_t now,
                          double dt, uint32_t balance_faults, ns_balance_output_t *o) {
    if (s->active_mode == NS_RUN_MODE_PREVIEW) {
        ns_change_mode(s, NS_RUN_MODE_HIP_HOLD, now);
        s->hip_enter_us = now;
        s->wheel_rejected = r->requested_mode == NS_RUN_MODE_BALANCE;
    }
    if (s->active_mode == NS_RUN_MODE_AXIS_VERIFY)
        return NS_LOCK_INVALID;
    bool running = s->active_mode == NS_RUN_MODE_BALANCE;
    uint32_t fault = running ? balance_faults : ns_check_hard_safety(p, d, imu, NS_RUN_MODE_HIP_HOLD, now);
    if (fault)
        return fault;
    fault = ns_enable_hips(s, d, ALL_HIPS, now, o);
    if (fault)
        return fault;
    if (s->hips_ready) {
        if (s->hip_ramp_us == now) {
            s->leg_u_filt = s->leg_slew_u = ns_start_u(p, o->hip_meas_sw_deg);
            s->motion_mix = ns_smoothstep(s->leg_u_filt);
        }
        fault = ns_pose_step(s, p, d, r, dt, now, o);
        if (fault)
            return fault;
    }

    if (r->requested_mode == NS_RUN_MODE_HIP_HOLD) {
        ns_change_mode(s, NS_RUN_MODE_HIP_HOLD, now);
        s->wheel_rejected = false;
    }
    if (s->active_mode != NS_RUN_MODE_BALANCE) {
        if (balance_faults || !imu || !imu->valid)
            o->wait_mask |= NS_WAIT_FEEDBACK;
        if (fabs(o->pitch_deg) > 14.0 || (imu && fabs(imu->roll_rad) > 14.0 * NS_DEG_TO_RAD))
            o->wait_mask |= NS_WAIT_POSE;
        if (fabs(r->cmd_vel_mps) > 0.001 || fabs(r->cmd_yaw_rads) > 0.001)
            o->wait_mask |= NS_WAIT_STICKS;
        if (r->requested_mode == NS_RUN_MODE_BALANCE) {
            /* A rejected high level is consumed. Never start later just because
             * the robot straightened or a joystick was released. */
            if (o->wait_mask || s->wheel_rejected) {
                s->wheel_rejected = true;
                o->wait_mask |= NS_WAIT_CH5;
            } else {
                ns_change_mode(s, NS_RUN_MODE_BALANCE, now);
            }
        }
    } else {
        o->wait_mask = 0U; /* entry conditions are not running faults */
    }
    return 0U;
}

static uint32_t ns_axis(ns_balance_state_t *s, const ns_balance_params_t *p, const ns_diag_context_t *d,
                        const ns_imu_sample_t *imu, const ns_balance_request_t *r, uint64_t now,
                        ns_balance_output_t *o) {
    unsigned ch = (unsigned)r->axis_verify_channel;
    if (s->axis_done)
        return 0U;
    if (ch >= NS_ACTUATOR_COUNT ||
        (s->active_mode != NS_RUN_MODE_PREVIEW && s->active_mode != NS_RUN_MODE_AXIS_VERIFY))
        return NS_LOCK_INVALID;
    uint32_t fault = ns_check_hard_safety(p, d, imu, NS_RUN_MODE_AXIS_VERIFY, now);
    if (fault)
        return fault;
    if (!d->channels[ch].seen_valid_state || d->channels[ch].last_rx_ts_us > now ||
        now - d->channels[ch].last_rx_ts_us > 1000ULL * (ch < 2 ? p->wheel_timeout_ms : p->hip_timeout_ms))
        return ch < 2 ? NS_LOCK_WHEEL_STALE : NS_LOCK_HIP_STALE;
    if (s->active_mode != NS_RUN_MODE_AXIS_VERIFY) {
        ns_change_mode(s, NS_RUN_MODE_AXIS_VERIFY, now);
        s->hip_enter_us = now;
    }
    if (now - s->mode_enter_us >= 1000ULL * p->axis_test_duration_ms) {
        ns_change_mode(s, NS_RUN_MODE_PREVIEW, now);
        s->axis_done = true;
        o->lock_reason_mask = NS_LOCK_USER_DISARMED;
        return 0U;
    }
    double dir = r->axis_verify_dir >= 0 ? 1.0 : -1.0;
    if (ch < 2) {
        o->wheel_out_amps[ch] = dir * ns_clamp(p->axis_test_wheel_amps, 0.0, 3.0);
    } else {
        unsigned i = ch - NS_CH_J3;
        fault = ns_enable_hips(s, d, (uint8_t)(1U << i), now, o);
        if (fault || !s->hips_ready)
            return fault;
        o->hip_cmd_kd[i] = 0.5;
        o->hip_cmd_tff_nm[i] = p->hip_cmd_sign[i] * dir * ns_clamp(p->axis_test_hip_torque_nm, 0.0, 3.5);
        ns_mit_budget(p, &d->channels[ch].last_damiao, o, i);
    }
    return 0U;
}

void ns_balance_step(ns_balance_state_t *s, const ns_balance_params_t *p, const ns_vehicle_config_t *cfg,
                     const ns_diag_context_t *d, const ns_imu_sample_t *imu, const ns_balance_request_t *r,
                     uint64_t now, ns_balance_output_t *o) {
    (void)cfg;
    if (!o)
        return;
    memset(o, 0, sizeof(*o));
    if (!s || !p || !d || !r) {
        o->lock_reason_mask = NS_LOCK_INVALID;
        return;
    }
    bool gap = s->last_step_us && (now < s->last_step_us || now - s->last_step_us > CONTROL_GAP_US);
    double dt = s->last_step_us && !gap ? (double)(now - s->last_step_us) * 1e-6 : 0.002;
    dt = ns_clamp(dt, 0.0005, 0.030);
    s->last_step_us = now;
    if (!(p->hip_kp > 0 && p->hip_kp <= 500 && p->hip_kd >= 0 && p->hip_kd <= 5 &&
          p->hip_max_torque_nm > 0.35 && p->hip_max_torque_nm <= 54 && p->hip_ramp_ms > 0 &&
          p->leg_rate_per_s > 0 && p->wheel_kt_nm_per_a > 0 && p->wheel_gear_ratio > 0 &&
          p->wheel_max_current_a > 0 && p->wheel_max_current_a <= 20 &&
          isfinite(p->lqr_k_theta_nm_per_rad) && isfinite(p->lqr_k_dtheta_nm_per_rads) &&
          isfinite(p->lqr_k_pos_nm_per_m) && isfinite(p->lqr_k_vel_nm_per_mps) &&
          isfinite(p->pitch_zero_trim_rad) && isfinite(r->cmd_leg_u) && isfinite(r->cmd_vel_mps) &&
          isfinite(r->cmd_yaw_rads))) {
        ns_balance_force_stop(s, o, NS_LOCK_INVALID);
        return;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const ns_channel_diag_t *c = &d->channels[NS_CH_J3 + i];
        const ns_damiao_feedback_t *fb = &c->last_damiao;
        if (!isfinite(p->hip_stand_target_sw_deg[i]) || !isfinite(fb->position_rad) ||
            !isfinite(fb->velocity_rad_s) || !isfinite(fb->torque_nm)) {
            ns_balance_force_stop(s, o, NS_LOCK_INVALID);
            return;
        }
        if (c->seen_valid_state) {
            ns_preview_candidate_hip_angle(fb->position_rad, p->hip_zero_320_rad[i], p->hip_fb_sign[i], 0.0,
                                           &o->hip_meas_sw_deg[i], NULL);
            if (fb->state_code == NS_DM_STATE_ENABLED)
                o->enabled_mask |= (uint8_t)(1U << i);
            o->hip_preview_raw_pos_rad[i] = fb->position_rad;
        }
        o->hip_target_sw_deg[i] = p->hip_stand_target_sw_deg[i];
    }
    if (imu && imu->valid &&
        (!isfinite(imu->pitch_rad) || !isfinite(imu->pitch_rate_rad_s) || !isfinite(imu->roll_rad) ||
         !isfinite(imu->yaw_rate_rad_s)))
        imu = NULL;
    double rate = imu && imu->valid ? imu->pitch_rate_rad_s : 0.0;
    double yaw = imu && imu->valid ? imu->yaw_rate_rad_s : 0.0;
    double v[2] = {0.0, 0.0};
    for (unsigned i = 0; i < 2; ++i) {
        if (d->channels[i].seen_valid_state)
            v[i] = p->wheel_fb_sign[i] * d->channels[i].last_c620.rotor_omega_rad_s * p->wheel_radius_m /
                   p->wheel_gear_ratio;
        if (!isfinite(v[i])) {
            ns_balance_force_stop(s, o, NS_LOCK_INVALID);
            return;
        }
    }
    double raw_v = 0.5 * (v[0] + v[1]) + rate * p->wheel_radius_m;
    s->wheel_vel_filt_mps += dt / (0.00709 + dt) * (raw_v - s->wheel_vel_filt_mps);
    double rate_tau = 0.0105 - 0.00806 * ns_smoothstep((fabs(rate) - 0.25) / 0.20);
    s->pitch_rate_filt_rads += dt / (rate_tau + dt) * (rate - s->pitch_rate_filt_rads);
    o->wheel_vel_mps = s->wheel_vel_filt_mps;
    o->pitch_rate_dps = rate * NS_RAD_TO_DEG;
    if (imu && imu->valid)
        o->pitch_deg = (imu->pitch_rad - p->pitch_zero_trim_rad - s->online_trim_rad) * NS_RAD_TO_DEG;

    uint32_t all = ns_check_hard_safety(p, d, imu, NS_RUN_MODE_BALANCE, now);
    if (fabs(o->wheel_vel_mps) > 2.20)
        all |= NS_LOCK_OVERSPEED;
    uint32_t fault = 0U;
    if (r->requested_mode == NS_RUN_MODE_PREVIEW) {
        if (r->reset_fault) {
            s->fault_latched = false;
            s->latched_mask = 0;
        }
        ns_change_mode(s, NS_RUN_MODE_PREVIEW, now);
        s->ack_mask = 0;
        s->enable_retry_us = 0;
        s->axis_done = s->hips_ready = s->wheel_rejected = false;
        s->hip_ff = s->settled_s = s->leg_rate = s->leg_u_filt = s->leg_slew_u = 0.0;
        s->vel_slew = s->yaw_slew = 0.0;
        s->wheel_pos_m = s->vel_ref_mps = s->yaw_ref_rads = s->online_trim_rad = 0.0;
        s->sat_time_s = s->still_time_s = 0.0;
        memset(s->tracking_s, 0, sizeof(s->tracking_s));
        memset(s->overload_s, 0, sizeof(s->overload_s));
        o->lock_reason_mask = all | NS_LOCK_USER_DISARMED;
    } else if (!s->fault_latched) {
        if (gap && s->active_mode != NS_RUN_MODE_PREVIEW)
            fault = NS_LOCK_CONTROL_GAP;
        else if (r->requested_mode == NS_RUN_MODE_AXIS_VERIFY)
            fault = ns_axis(s, p, d, imu, r, now, o);
        else if (r->requested_mode == NS_RUN_MODE_HIP_HOLD || r->requested_mode == NS_RUN_MODE_BALANCE)
            fault = ns_stance(s, p, d, imu, r, now, dt, all, o);
        else
            fault = NS_LOCK_INVALID;
    }
    if (fault || s->fault_latched) {
        ns_balance_force_stop(s, o, fault);
        return;
    }
    o->active_mode = s->active_mode;
    o->mode_elapsed_ms = (uint32_t)((now - s->mode_enter_us) / 1000ULL);
    ns_wheel_step(s, p, r, dt, v[0], v[1], yaw, o);
    if (s->hips_ready && (s->active_mode == NS_RUN_MODE_HIP_HOLD || s->active_mode == NS_RUN_MODE_BALANCE))
        ns_hip_outputs(s, p, d, dt, o);
    for (unsigned i = 0; i < 2; ++i)
        o->wheel_c620_raw_cmd[i] =
            ns_c620_amps_to_raw(p->wheel_cmd_sign[i] * o->wheel_out_amps[i], p->wheel_max_current_a);
}

const char *ns_run_mode_str(ns_run_mode_t m) {
    switch (m) {
        case NS_RUN_MODE_PREVIEW:
            return "PREVIEW";
        case NS_RUN_MODE_AXIS_VERIFY:
            return "AXIS_VERIFY";
        case NS_RUN_MODE_HIP_HOLD:
            return "HIP_HOLD";
        case NS_RUN_MODE_BALANCE:
            return "BALANCE";
        default:
            return "UNKNOWN";
    }
}
