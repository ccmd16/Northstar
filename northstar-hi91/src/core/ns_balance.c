#include "northstar/ns_balance.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_protocol.h"

#include <math.h>
#include <string.h>

static double ns_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* Velocity feedback has the inverted-pendulum sign. Keep its local gain.
 * As the pitch term approaches saturation, progressively limit only the
 * part of translation torque opposing it. Rate damping stays independent. */
static double ns_recovery_motion(double pitch_rad, double pitch_nm, double motion_nm) {
    const double blend = ns_clamp((fabs(pitch_rad) * NS_RAD_TO_DEG - 5.0) / 4.0, 0.0, 1.0);
    if (blend <= 0.0 || pitch_nm * motion_nm >= 0.0) return motion_nm;
    const double limit = 0.35 * fabs(pitch_nm);
    const double weight = blend * blend * (3.0 - 2.0 * blend);
    return motion_nm + weight * (ns_clamp(motion_nm, -limit, limit) - motion_nm);
}

/* Set the new hold point once, at the end of a stop. A near-zero wheel
 * speed on a later reversal must not keep moving the reference. */
static bool ns_wait_for_stop(ns_balance_state_t *st, bool moving, bool stopped,
                             bool slow_and_level, double dt_s) {
    if (moving) {
        st->stop_left_ms = 1200U;
        st->stop_still_ms = 0U;
    } else if (st->stop_left_ms > 0U) {
        const uint16_t tick_ms = (uint16_t)(dt_s * 1000.0 + 0.5);
        st->stop_still_ms = stopped ? (uint16_t)(st->stop_still_ms + tick_ms) : 0U;
        /* At low speed, avoid losing the last 300 ms of position feedback.
         * Retain the original coast window for fast or turning releases. */
        if (st->stop_still_ms >= 120U || st->stop_left_ms <= tick_ms ||
            (slow_and_level && st->stop_left_ms <= 300U + tick_ms)) {
            st->stop_left_ms = 0U;
            st->stop_still_ms = 0U;
        } else {
            st->stop_left_ms -= tick_ms;
        }
    }
    return st->stop_left_ms != 0U;
}

static double ns_fade_out(double value, double full, double off) {
    const double t = ns_clamp((fabs(value) - full) / (off - full), 0.0, 1.0);
    return 1.0 - t * t * (3.0 - 2.0 * t);
}

/* Settled height only. Scale the existing common demand, never inject a
 * fixed breakaway torque or carry its sign across a reversal. */
static double ns_hold_assist(ns_balance_state_t *st, const ns_balance_output_t *out,
                             const ns_balance_request_t *req, double dt_s, double yaw_rate,
                             double left, double right, double common_nm) {
    if (out->active_mode != NS_RUN_MODE_BALANCE || out->mode_elapsed_ms < 2000U ||
        req->cmd_vel_mps != 0.0 || req->cmd_yaw_rads != 0.0 || st->vel_ref_mps != 0.0 ||
        st->stop_left_ms != 0U || st->rear_low_start || st->leg_rate_e5 != 0 ||
        fabs(req->cmd_leg_u - st->leg_u_filt) >= 0.01) {
        st->hold_ramp_ms = 0U;
        return 0.0;
    }
    const double weight = ns_fade_out(out->wheel_vel_mps, 0.08, 0.16) *
                          ns_fade_out(left, 0.16, 0.24) * ns_fade_out(right, 0.16, 0.24) *
                          ns_fade_out(out->pitch_deg * NS_DEG_TO_RAD, 0.055, 0.080) *
                          ns_fade_out(out->pitch_rate_dps * NS_DEG_TO_RAD, 0.19, 0.34) *
                          ns_fade_out(yaw_rate, 0.10, 0.20);
    if (st->hold_ramp_ms < 300U) {
        st->hold_ramp_ms += (uint16_t)(dt_s * 1000.0 + 0.5);
        if (st->hold_ramp_ms > 300U) st->hold_ramp_ms = 300U;
    }
    const double ramp = 1.0 - ns_fade_out(st->hold_ramp_ms, 0.0, 300.0);
    return ramp * weight * ns_clamp(0.20 * common_nm, -0.05, 0.05);
}

/* Dec 30 rear starts began 24..28 degrees behind the low pose. Only
 * truncate that same four-joint path, never extrapolate another pose.
 * The staged pose helps enter the pitch gate. Restore the proven low
 * pose as wheel authority ramps in, not after upright has been reached. */
enum { NS_START_BLEND_MS = 400, NS_READY_MS = 250 };
static double ns_rear_fraction(const ns_balance_state_t *st, const ns_balance_params_t *p) {
    if (!st->rear_low_start || st->rear_release_ms >= NS_START_BLEND_MS) return 0.0;
    if (st->rear_retry) {
        return (1.0 - ns_fade_out(st->retry_blend_ms, 0.0, 1200.0)) *
               ns_fade_out(st->rear_release_ms, 0.0, NS_START_BLEND_MS);
    }
    double largest = 0.0, smallest = 35.0;
    for (int i = 0; i < 4; ++i) {
        const double gap = p->hip_stand_target_sw_deg[i] - st->hip_ramp_start_sw_deg[i];
        if (!(gap >= 19.0 && gap <= 34.0)) return 0.0;
        if (gap > largest) largest = gap;
        if (gap < smallest) smallest = gap;
    }
    if (largest - smallest > 6.0) return 0.0;
    return ns_clamp(5.6 / largest, 0.0, 0.20) * ns_fade_out(st->rear_release_ms, 0.0, NS_START_BLEND_MS);
}

static void ns_clear_retry(ns_balance_state_t *st) {
    st->watch_rear_rest = false;
    st->rear_retry = false;
    st->ch5_consumed = false;
    st->retry_still_ms = 0U;
    st->retry_blend_ms = 0U;
}

/* During the field stop the chassis rolled for over two seconds after
 * changing mode. A rear rest is observable only later, in HIP_HOLD.
 * One deliberate switch request authorizes the hip-only transition.
 * A separate low dwell and fresh request are required for wheel output. */
static void ns_watch_rear_stop(ns_balance_state_t *st, const ns_balance_params_t *p,
                               const ns_balance_output_t *out, const ns_balance_request_t *req,
                               double raw_deg, bool still, uint16_t tick_ms) {
    if (!st->watch_rear_rest || st->rear_low_start) return;
    bool supported = p->use_payload_trim && still && raw_deg >= -15.0 && raw_deg < -14.0 &&
                     st->leg_u_filt < 0.002 && req->cmd_leg_u < 0.002;
    for (int i = 0; i < 4; ++i) {
        if (fabs(out->hip_meas_sw_deg[i] - p->hip_stand_target_sw_deg[i]) > 3.0) supported = false;
    }
    const bool low = req->requested_mode == NS_RUN_MODE_HIP_HOLD &&
                     req->ch5_raw >= 172U && req->ch5_raw <= 1200U;
    if (low && supported) {
        if (st->retry_still_ms < 250U) st->retry_still_ms += tick_ms;
        return;
    }
    if (raw_deg < -14.0 && req->requested_mode == NS_RUN_MODE_BALANCE) {
        if (supported && !st->ch5_consumed && st->retry_still_ms >= 250U &&
            req->ch5_raw >= 1550U && req->ch5_raw <= 1811U) {
            st->rear_retry = true;
            st->watch_rear_rest = false;
            st->rear_low_start = true;
            st->rear_ready_ms = 0U;
            st->rear_release_ms = 0U;
            st->retry_blend_ms = 0U;
        }
        st->ch5_consumed = true;
    }
    st->retry_still_ms = 0U;
}

/* The old split limiter was 0.70 * 0.20 = 0.14/s. Keep that ceiling,
 * ramp the rate through zero on reversals and slow down under pitch or
 * speed disturbance. Use the same progress for hip targets and feedforward. */
static void ns_height_step(ns_balance_state_t *st, double goal, double tilt, double dt_s) {
    const double gap = goal - st->leg_u_filt;
    if (st->active_mode != NS_RUN_MODE_BALANCE || st->rear_low_start) {
        st->leg_rate_e5 = 0;
        st->leg_u_filt += 0.20 * ns_clamp(gap, -0.70 * dt_s, 0.70 * dt_s);
        return;
    }
    /* The height knob alternates between codes 1610 and 1612 when still.
     * Ignore that noise only at rest so a moving target can finish. */
    if (!st->leg_rate_e5 && fabs(gap) <= 2.1 / 1639.0) return;
    const double quiet = ns_fade_out(tilt, 1.0, 4.0) *
                         ns_fade_out(st->wheel_vel_filt_mps, 0.12, 0.32);
    const double limit = 0.085 + 0.055 * quiet;
    const double demand = ns_clamp(6.0 * gap, -limit, limit);
    const double rate = st->leg_rate_e5 * 1e-5;
    const double next = rate + ns_clamp(demand - rate, -0.84 * dt_s, 0.84 * dt_s);
    st->leg_rate_e5 = (int16_t)(next * 1e5 + (next >= 0.0 ? 0.5 : -0.5));
    st->leg_u_filt = ns_clamp(st->leg_u_filt + next * dt_s, 0.0, 1.0);
    if (fabs(gap) < 0.000001 && fabs(next) < 0.0002) {
        st->leg_rate_e5 = 0;
        st->leg_u_filt = goal;
    }
}

/* Loaded chassis, 2026-12-30. Offsets from the original IMU reference
 * follow the filtered hip command. The tall endpoint is provisional. */
static double ns_payload_trim_rad(double leg_u) {
    const double ch7 = 1811.0 - 1639.0 * leg_u;
    const double low = ns_clamp((1810.0 - ch7) / 200.0, 0.0, 1.0);
    const double high = ns_clamp((1610.0 - ch7) / 1438.0, 0.0, 1.0);
    return (2.70 + low * (3.95 - 2.70) + high * (4.20 - 3.95)) * NS_DEG_TO_RAD;
}

void ns_balance_params_init_default(ns_balance_params_t *p) {
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));

    /* 2026-12-22 bench calibration defaults */
    p->hip_zero_320_rad[0] = -1.431487; /* J3 left front */
    p->hip_zero_320_rad[1] =  1.155299; /* J4 left rear */
    p->hip_zero_320_rad[2] = -0.463302; /* J5 right front */
    p->hip_zero_320_rad[3] =  1.706912; /* J6 right rear */

    p->hip_fb_sign[0]  = +1; p->hip_cmd_sign[0]  = +1;
    p->hip_fb_sign[1]  = +1; p->hip_cmd_sign[1]  = +1;
    p->hip_fb_sign[2]  = -1; p->hip_cmd_sign[2]  = -1;
    p->hip_fb_sign[3]  = -1; p->hip_cmd_sign[3]  = -1;

    p->wheel_fb_sign[0]  = -1; p->wheel_cmd_sign[0]  = -1; /* W1 left */
    p->wheel_fb_sign[1]  = +1; p->wheel_cmd_sign[1]  = +1; /* W2 right */

    p->wheel_gear_ratio  = 268.0 / 17.0;
    p->wheel_radius_m    = 0.050;
    p->wheel_kt_nm_per_a = (0.3 / (3591.0 / 187.0)) * (268.0 / 17.0);

    /*
     * Fixed-leg-height upright standing target (software angle relative to A320):
     *   Exact 140 mm + 7 deg rear-swept stance (wheel axle shifted 17.06 mm back under CoM):
     *     J3: -104.95 deg, J4: -27.64 deg, J5: -103.86 deg, J6: -27.67 deg
     *   Motor-internal MIT Kp=120, Kd=3.2 + exact 7-deg gravity feedforward (+6.50 / -7.08 Nm).
     */
    p->hip_stand_target_sw_deg[0] = -104.95; /* J3 left front  */
    p->hip_stand_target_sw_deg[1] =  -27.64; /* J4 left rear   */
    p->hip_stand_target_sw_deg[2] = -103.86; /* J5 right front */
    p->hip_stand_target_sw_deg[3] =  -27.67; /* J6 right rear  */

    p->hip_kp = 90.0;  /* Firm tall-leg support + high kd=4.2 kills hip buzz */
    p->hip_kd = 4.2;
    p->hip_max_torque_nm = 14.0;
    p->hip_ramp_ms = 1200U;

    /* Calm, resonance-free LQR base gains across full 140..320 mm height range */
    p->lqr_k_theta_nm_per_rad   = 10.50;
    p->lqr_k_dtheta_nm_per_rads =  1.35;
    p->lqr_k_vel_nm_per_mps     =  2.40;
    p->lqr_k_pos_nm_per_m       =  0.85;
    p->yaw_damping_nm_per_rads  =  1.05;
    p->pitch_zero_trim_rad      = -0.0050;
    p->use_payload_trim         = true;
    p->wheel_max_current_a      =  6.5;    /* Smooth, controlled torque ceiling */

    p->axis_test_wheel_amps     = 1.5;
    p->axis_test_hip_torque_nm  = 1.8;
    p->axis_test_duration_ms    = 400U;

    p->max_tilt_deg     = 22.0; /* Catches real fall/tip-over before dragging wheels */
    p->imu_timeout_ms   = 30U;
    p->wheel_timeout_ms = 30U;
    p->hip_timeout_ms   = 60U;
    p->hip_overtemp_c   = 85;
    p->wheel_overtemp_c = 100;
}

void ns_balance_state_init(ns_balance_state_t *st) {
    if (st == NULL) {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->active_mode = NS_RUN_MODE_PREVIEW;
}

static uint32_t ns_check_hard_safety(const ns_balance_params_t *p,
                                     const ns_diag_context_t   *diag,
                                     const ns_imu_sample_t     *imu,
                                     ns_run_mode_t              target_mode,
                                     uint64_t                   now_us) {
    uint32_t mask = NS_LOCK_NONE;
    uint32_t i;

    /* 1. IMU check (required for BALANCE, reported in PREVIEW) */
    if (imu == NULL || !imu->valid ||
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
        if (!cd->seen_valid_state ||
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
        if (!cd->seen_valid_state ||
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

    /* Filter mask by what each mode actually needs (no over-protection!) */
    if (target_mode == NS_RUN_MODE_AXIS_VERIFY) {
        /* Axis verify only cares about motor hardware fault or overtemp */
        mask &= (NS_LOCK_MOTOR_FAULT | NS_LOCK_OVERTEMP);
    } else if (target_mode == NS_RUN_MODE_HIP_HOLD) {
        /* 4-hip hold on stand does NOT require wheel feedback or IMU upright tilt */
        mask &= (NS_LOCK_HIP_STALE | NS_LOCK_MOTOR_FAULT | NS_LOCK_OVERTEMP);
    }
    return mask;
}

/* A fresh, fault-free feedback packet may still report a disabled motor. */
static bool ns_all_hips_enabled(const ns_diag_context_t *diag) {
    for (int i = 0; i < 4; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
        if (!cd->seen_valid_state || cd->last_damiao.state_code != NS_DM_STATE_ENABLED)
            return false;
    }
    return true;
}

static bool ns_hips_tracking(const ns_balance_state_t *st, const ns_balance_output_t *out) {
    for (int i = 0; i < 4; ++i) {
        if (fabs(st->last_hold_target_deg[i] - out->hip_meas_sw_deg[i]) > 4.0) return false;
    }
    return true;
}

/* Only for initial lift. The good rear trace crossed 0.45 m/s on its
 * way upright. Reject continued acceleration without righting motion,
 * not speed alone. Never apply this test to subsequent driving. */
static bool ns_launch_stalled(ns_balance_state_t *st, double tilt, double rate,
                              double left, double right, uint32_t elapsed_ms, uint16_t dt_ms) {
    if (!st->monitor_launch) return false;
    if (fabs(tilt) < 5.0 || elapsed_ms > 1050U) {
        st->monitor_launch = false;
        st->start_stall_ms = 0U;
        return false;
    }
    const double righting_dps = (tilt < 0.0 ? rate : -rate) * NS_RAD_TO_DEG;
    const bool running = fabs(left) > 0.45 || fabs(right) > 0.45;
    const bool stuck = elapsed_ms >= 380U && fabs(tilt) > 9.0 &&
                       righting_dps < 8.0 && (running || elapsed_ms >= 680U);
    st->start_stall_ms = stuck ? (uint16_t)(st->start_stall_ms + dt_ms) : 0U;
    return st->start_stall_ms >= 70U;
}

void ns_balance_step(ns_balance_state_t         *st,
                     const ns_balance_params_t  *params,
                     const ns_vehicle_config_t  *cfg,
                     const ns_diag_context_t    *diag,
                     const ns_imu_sample_t      *imu,
                     const ns_balance_request_t *req,
                     uint64_t                    now_us,
                     ns_balance_output_t        *out) {
    uint32_t i;
    double dt_s = 0.002;
    uint32_t lock_mask;
    double v_left_mps = 0.0, v_right_mps = 0.0;
    double pitch_err_rad = 0.0, pitch_rate = 0.0, yaw_rate = 0.0;
    double tau_bal_nm, tau_yaw_nm;

    (void)cfg;
    if (st == NULL || params == NULL || diag == NULL || req == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    if (st->last_step_us > 0ULL && now_us > st->last_step_us) {
        dt_s = ((double)(now_us - st->last_step_us)) * 1e-6;
        dt_s = ns_clamp(dt_s, 0.0005, 0.05);
    }
    st->last_step_us = now_us;

    /* 1. Compute live measured angles & velocities (always active, even in PREVIEW) */
    for (i = 0U; i < 4U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
        if (cd->seen_valid_state) {
            double sw_deg = 0.0;
            ns_preview_candidate_hip_angle(cd->last_damiao.position_rad,
                                           params->hip_zero_320_rad[i],
                                           params->hip_fb_sign[i],
                                           0.0,
                                           &sw_deg,
                                           NULL);
            out->hip_meas_sw_deg[i] = sw_deg;
        }
        out->hip_target_sw_deg[i] = params->hip_stand_target_sw_deg[i];
    }

    if (diag->channels[NS_CH_W1].seen_valid_state) {
        double rotor_rads = diag->channels[NS_CH_W1].last_c620.rotor_omega_rad_s;
        v_left_mps = ((double)params->wheel_fb_sign[0]) * (rotor_rads / params->wheel_gear_ratio) *
                     params->wheel_radius_m;
    }
    if (diag->channels[NS_CH_W2].seen_valid_state) {
        double rotor_rads = diag->channels[NS_CH_W2].last_c620.rotor_omega_rad_s;
        v_right_mps = ((double)params->wheel_fb_sign[1]) * (rotor_rads / params->wheel_gear_ratio) *
                      params->wheel_radius_m;
    }
    if (imu != NULL && imu->valid) {
        pitch_rate = imu->pitch_rate_rad_s;
        yaw_rate = imu->yaw_rate_rad_s;
    }
    /* Ground-frame wheel axle velocity includes body pitch rotation: (omega_wheel + pitch_rate) * R */
    {
        double raw_v = 0.5 * (v_left_mps + v_right_mps) + pitch_rate * params->wheel_radius_m;
        /* Fast rate tracking when swinging hard (>20 deg/s), smooth LPF when standing still (no 10 Hz buzz) */
        double dp_alpha = (fabs(pitch_rate) > 0.35) ? 0.45 : 0.16;
        st->wheel_vel_filt_mps += 0.22 * (raw_v - st->wheel_vel_filt_mps);
        st->pitch_rate_filt_rads += dp_alpha * (pitch_rate - st->pitch_rate_filt_rads);
        out->wheel_vel_mps = st->wheel_vel_filt_mps;
    }

    /* Rear rest on the loaded chassis can be just outside the 14 deg
     * entry gate. Stage at the normal low stance while hips alone hold.
     * Never roll the wheels to pull a stationary chassis through the gate. */
    if (req->requested_mode == NS_RUN_MODE_PREVIEW || st->fault_latched ||
        req->requested_mode == NS_RUN_MODE_AXIS_VERIFY) {
        ns_clear_retry(st);
        st->rear_low_start = false;
        st->rear_release_ms = 0U;
        st->rear_ready_ms = 0;
    } else if (req->requested_mode == NS_RUN_MODE_HIP_HOLD &&
               st->active_mode == NS_RUN_MODE_PREVIEW && params->use_payload_trim &&
               imu != NULL && imu->valid &&
               (imu->pitch_rad - params->pitch_zero_trim_rad) * NS_RAD_TO_DEG < -7.0 &&
               req->cmd_leg_u <= 0.15) {
        st->rear_low_start = true;
        st->rear_release_ms = 0U;
        st->rear_ready_ms = 0;
    }

    /* 2. Mode transitions & latched hard-safety evaluation (NEVER auto-re-arms after a fall/runaway!) */
    if (req->requested_mode == NS_RUN_MODE_PREVIEW) {
        /* Explicit disarm (CH11 low / USER_KEY / 'x') clears latched fault */
        st->fault_latched = false;
        st->latched_mask = NS_LOCK_NONE;
        st->sat_time_s = 0.0;
        lock_mask = ns_check_hard_safety(params, diag, imu, NS_RUN_MODE_BALANCE, now_us);
        lock_mask |= NS_LOCK_USER_DISARMED;
        st->active_mode = NS_RUN_MODE_PREVIEW;
        st->hip_ramp_latched = false;
        st->wheel_pos_m = 0.0;
        st->vel_ref_mps = 0.0;
        st->online_trim_rad = 0.0;
        st->still_time_s = 0.0;
    } else if (st->fault_latched) {
        /* Stay strictly disarmed until user pulls CH11 low */
        lock_mask = st->latched_mask | NS_LOCK_FAULT_LATCHED;
        st->active_mode = NS_RUN_MODE_PREVIEW;
        st->hip_ramp_latched = false;
        st->wheel_pos_m = 0.0;
        st->vel_ref_mps = 0.0;
    } else {
        ns_run_mode_t eff_req = req->requested_mode;
        if (st->active_mode == NS_RUN_MODE_HIP_HOLD) {
            const bool low = req->requested_mode == NS_RUN_MODE_HIP_HOLD &&
                             req->ch5_raw >= 172U && req->ch5_raw <= 1200U;
            if (low) st->ch5_consumed = false;
            const double raw_deg = imu && imu->valid ?
                (imu->pitch_rad - params->pitch_zero_trim_rad) * NS_RAD_TO_DEG : 0.0;
            const bool still = imu != NULL && imu->valid &&
                fabs(imu->roll_rad) <= 5.0 * NS_DEG_TO_RAD &&
                fabs(pitch_rate) < 0.08 && fabs(yaw_rate) < 0.20 &&
                fabs(v_left_mps) < 0.02 && fabs(v_right_mps) < 0.02 &&
                req->cmd_vel_mps == 0.0 && req->cmd_yaw_rads == 0.0 &&
                ns_check_hard_safety(params, diag, imu, NS_RUN_MODE_BALANCE, now_us) == 0U;
            const uint16_t ms = (uint16_t)(dt_s * 1000.0 + 0.5);
            ns_watch_rear_stop(st, params, out, req, raw_deg, still, ms);
            if (st->ch5_consumed && eff_req == NS_RUN_MODE_BALANCE) eff_req = NS_RUN_MODE_HIP_HOLD;
            /* Both directions require settled hips, fresh feedback, and a
             * new low-to-high request. A held switch never queues a launch. */
            const bool stage_ready = !st->rear_low_start ||
                ((!st->rear_retry || st->retry_blend_ms >= 1200U ||
                   st->rear_release_ms >= NS_START_BLEND_MS) &&
                 (ns_rear_fraction(st, params) == 0.0 ||
                  (st->rear_release_ms == 0U && raw_deg < -7.0)) &&
                 st->leg_u_filt < 0.002 && req->cmd_leg_u <= 0.15);
            const bool ready = still && fabs(raw_deg) <= 14.0 && stage_ready &&
                now_us >= st->mode_enter_us + 1000ULL * params->hip_ramp_ms &&
                ns_all_hips_enabled(diag) && ns_hips_tracking(st, out);
            if (eff_req == NS_RUN_MODE_BALANCE) {
                if (!ready || st->rear_ready_ms < NS_READY_MS ||
                    req->ch5_raw < 1550U || req->ch5_raw > 1811U) {
                    eff_req = NS_RUN_MODE_HIP_HOLD;
                    st->ch5_consumed = true;
                }
                st->rear_ready_ms = 0U;
            } else if (!ready || !low) {
                st->rear_ready_ms = 0U;
            } else if (st->rear_ready_ms < NS_READY_MS) {
                st->rear_ready_ms += ms;
            }
        }
        /* Safe engage gate: do not enter BALANCE if chassis is already tilted > 14 deg */
        if (eff_req == NS_RUN_MODE_BALANCE && st->active_mode != NS_RUN_MODE_BALANCE &&
            imu != NULL && imu->valid) {
            double p_deg = fabs((imu->pitch_rad - params->pitch_zero_trim_rad) * NS_RAD_TO_DEG);
            double r_deg = fabs(imu->roll_rad * NS_RAD_TO_DEG);
            if (p_deg > 14.0 || r_deg > 14.0) {
                eff_req = NS_RUN_MODE_HIP_HOLD;
            }
        }
        lock_mask = ns_check_hard_safety(params, diag, imu, eff_req, now_us);
        if (eff_req == NS_RUN_MODE_BALANCE && fabs(out->wheel_vel_mps) > 2.20) {
            lock_mask |= NS_LOCK_OVERSPEED;
        }
        if (eff_req == NS_RUN_MODE_BALANCE && !ns_all_hips_enabled(diag))
            lock_mask |= NS_LOCK_HIP_DISABLED;
        if (!lock_mask && st->active_mode == NS_RUN_MODE_BALANCE &&
            eff_req == NS_RUN_MODE_BALANCE && st->monitor_launch) {
            const double trim = params->use_payload_trim ? ns_payload_trim_rad(st->leg_u_filt) : 0.0;
            const double tilt = (imu->pitch_rad - params->pitch_zero_trim_rad - trim -
                                 st->online_trim_rad) * NS_RAD_TO_DEG;
            if (ns_launch_stalled(st, tilt, st->pitch_rate_filt_rads, v_left_mps, v_right_mps,
                                  (uint32_t)((now_us - st->mode_enter_us) / 1000ULL),
                                  (uint16_t)(dt_s * 1000.0 + 0.5)))
                lock_mask |= NS_LOCK_START_STALLED;
        }
        if (lock_mask != NS_LOCK_NONE) {
            /* Latch fault so robot NEVER bounces and re-launches after a fall or runaway! */
            st->fault_latched = true;
            st->latched_mask = lock_mask;
            lock_mask |= NS_LOCK_FAULT_LATCHED;
            st->active_mode = NS_RUN_MODE_PREVIEW;
            st->hip_ramp_latched = false;
            st->wheel_pos_m = 0.0;
            st->vel_ref_mps = 0.0;
            st->online_trim_rad = 0.0;
            st->still_time_s = 0.0;
            st->sat_time_s = 0.0;
        } else if (st->active_mode != eff_req) {
            ns_run_mode_t prev_mode = st->active_mode;
            if (prev_mode == NS_RUN_MODE_BALANCE && eff_req == NS_RUN_MODE_HIP_HOLD &&
                !st->rear_low_start) {
                ns_clear_retry(st);
                st->watch_rear_rest = true;
            }
            st->monitor_launch = prev_mode == NS_RUN_MODE_HIP_HOLD &&
                                 eff_req == NS_RUN_MODE_BALANCE;
            st->start_stall_ms = 0U;
            st->rear_ready_ms = 0U;
            st->active_mode = eff_req;
            st->mode_enter_us = now_us;
            st->wheel_pos_m = 0.0;
            st->vel_ref_mps = 0.0;
            st->still_time_s = 0.0;
            st->sat_time_s = 0.0;
            st->online_trim_rad = 0.0;
            /* Only re-latch hip ramp when coming from PREVIEW/AXIS_VERIFY, NOT when switching HIP_HOLD <-> BALANCE */
            if (prev_mode != NS_RUN_MODE_HIP_HOLD && prev_mode != NS_RUN_MODE_BALANCE) {
                for (i = 0U; i < 4U; ++i) {
                    st->hip_ramp_start_sw_deg[i] = out->hip_meas_sw_deg[i];
                }
                st->hip_ramp_latched = true;
            } else {
                st->hip_ramp_latched = false;
            }
        }
    }

    /* Auto-disarm single-axis verification when pulse duration completes */
    if (st->active_mode == NS_RUN_MODE_AXIS_VERIFY) {
        uint64_t el_us = (now_us >= st->mode_enter_us) ? (now_us - st->mode_enter_us) : 0ULL;
        if (el_us >= ((uint64_t)params->axis_test_duration_ms * 1000ULL)) {
            st->active_mode = NS_RUN_MODE_PREVIEW;
            lock_mask |= NS_LOCK_USER_DISARMED;
        }
    }

    if (st->active_mode == NS_RUN_MODE_PREVIEW) {
        st->monitor_launch = false;
        st->start_stall_ms = 0U;
        st->rear_ready_ms = 0U;
    }
    out->active_mode = st->active_mode;
    out->lock_reason_mask = lock_mask;
    out->mode_elapsed_ms = (uint32_t)((now_us >= st->mode_enter_us) ?
                                      ((now_us - st->mode_enter_us) / 1000ULL) : 0ULL);

    /* 3. CH7 selects a joint trajectory. Commanded height is not measured length. */
    double rear_fraction = 0.0;
    {
        double target_u = ns_clamp(req->cmd_leg_u, 0.0, 1.0);
        const double raw_deg = (imu && imu->valid) ?
            (imu->pitch_rad - params->pitch_zero_trim_rad) * NS_RAD_TO_DEG : 0.0;
        const double tilt = raw_deg - (params->use_payload_trim ?
            ns_payload_trim_rad(st->leg_u_filt) * NS_RAD_TO_DEG : 0.0) - st->online_trim_rad * NS_RAD_TO_DEG;
        if (st->active_mode == NS_RUN_MODE_PREVIEW) {
            ns_clear_retry(st);
            st->rear_low_start = false;
            st->rear_release_ms = 0U;
        }
        if (st->rear_low_start) {
            if (st->rear_retry && st->active_mode == NS_RUN_MODE_HIP_HOLD &&
                imu != NULL && imu->valid && now_us >= imu->timestamp_us &&
                now_us - imu->timestamp_us <= (uint64_t)params->imu_timeout_ms * 1000ULL &&
                st->retry_blend_ms < 1200U && raw_deg < -7.0 && st->rear_release_ms == 0U) {
                st->retry_blend_ms += (uint16_t)(dt_s * 1000.0 + 0.5);
                if (st->retry_blend_ms > 1200U) st->retry_blend_ms = 1200U;
            }
            /* Use a smooth common-angle release. Keep the first output
             * identical to HOLD and finish even on an interrupted start. */
            const bool lifting = st->active_mode == NS_RUN_MODE_BALANCE &&
                                 out->mode_elapsed_ms > 0U;
            const bool unstaging = st->active_mode == NS_RUN_MODE_HIP_HOLD &&
                (st->rear_release_ms != 0U ||
                 (out->mode_elapsed_ms >= params->hip_ramp_ms && raw_deg >= -7.0));
            if (imu && imu->valid && (lifting || unstaging) &&
                st->rear_release_ms < NS_START_BLEND_MS) {
                st->rear_release_ms += (uint16_t)(dt_s * 1000.0 + 0.5);
                if (st->rear_release_ms > NS_START_BLEND_MS)
                    st->rear_release_ms = NS_START_BLEND_MS;
            }
            rear_fraction = ns_rear_fraction(st, params);
            if (st->active_mode == NS_RUN_MODE_BALANCE && out->mode_elapsed_ms >= 800U &&
                rear_fraction == 0.0) {
                st->rear_low_start = false;
                ns_clear_retry(st);
            } else {
                target_u = 0.0;
            }
        }
        ns_height_step(st, target_u, tilt, dt_s);
    }

    /* Only the wheel controller and its reported error use the payload
     * correction. The entry and hard tilt gates keep the IMU reference. */
    if (imu != NULL && imu->valid) {
        double target = params->pitch_zero_trim_rad + st->online_trim_rad;
        if (params->use_payload_trim) {
            target += ns_payload_trim_rad(st->leg_u_filt);
        }
        pitch_err_rad = imu->pitch_rad - target;
        out->pitch_deg = pitch_err_rad * NS_RAD_TO_DEG;
        out->pitch_rate_dps = pitch_rate * NS_RAD_TO_DEG;
    }

    /* Compute preview & live balance wheel commands (with CH2 1.5 m/s drive + CH1 turn + gentle height scaling) */
    {
        bool driving = false;
        /* Cap speed smoothly at taller leg heights (1.5 m/s low -> 1.1 m/s tall) for safety */
        double v_cap = 1.50 - 0.40 * st->leg_u_filt;
        double cmd_v = ns_clamp(req->cmd_vel_mps, -v_cap, v_cap);
        double cmd_yaw = ns_clamp(req->cmd_yaw_rads, -2.4, 2.4);
        /* Gentle height scaling so tall 320 mm leg NEVER hits the 10 Hz k_dtheta resonance */
        double h_scale_th  = 1.0 + 0.18 * st->leg_u_filt;
        double h_scale_dth = 1.0 + 0.15 * st->leg_u_filt;
        if (st->active_mode == NS_RUN_MODE_BALANCE) {
            /* Brake to zero before changing direction. Only soften pickup,
             * so reversing never ramps down more slowly than centering. */
            const double target_v = cmd_v * st->vel_ref_mps < 0.0 ? 0.0 : cmd_v;
            const bool pickup = fabs(target_v) > fabs(st->vel_ref_mps);
            const double dv_max = (pickup ? 0.75 : 1.35) * dt_s;
            st->vel_ref_mps += ns_clamp(target_v - st->vel_ref_mps, -dv_max, dv_max);
            driving = (fabs(cmd_v) > 0.02) || (fabs(st->vel_ref_mps) > 0.02);
            const bool moving = driving || fabs(cmd_yaw) > 0.05 ||
                fabs(pitch_err_rad) > 5.0 * NS_DEG_TO_RAD || fabs(st->pitch_rate_filt_rads) > 0.50;
            const bool level = fabs(pitch_err_rad) < 3.0 * NS_DEG_TO_RAD &&
                fabs(st->pitch_rate_filt_rads) < 0.18 && fabs(yaw_rate) < 0.20;
            const bool stopped = level && fabs(out->wheel_vel_mps) < 0.045 &&
                fabs(v_left_mps) < 0.06 && fabs(v_right_mps) < 0.06;
            const bool slow = level && cmd_v == 0.0 && cmd_yaw == 0.0 && st->vel_ref_mps == 0.0 &&
                fabs(out->wheel_vel_mps) < 0.16 && fabs(v_left_mps) < 0.20 && fabs(v_right_mps) < 0.20;
            if (ns_wait_for_stop(st, moving, stopped, slow, dt_s)) {
                /* Discard coast distance while the speed loop decelerates. */
                st->wheel_pos_m *= 0.90;
                st->still_time_s = 0.0;
            } else {
                st->wheel_pos_m = ns_clamp(st->wheel_pos_m + out->wheel_vel_mps * dt_s, -0.35, 0.35);
                /* A reversal can have zero mean speed far from the hold point.
                 * Leave the position and velocity loops active there. Learn
                 * pitch bias only after both wheels settle near the reference. */
                const bool settled =
                    st->leg_rate_e5 == 0 && !st->rear_low_start &&
                    fabs(st->wheel_pos_m) <= 0.08 &&
                    fabs(v_left_mps) <= 0.02 && fabs(v_right_mps) <= 0.02 &&
                    fabs(out->wheel_vel_mps) <= 0.02 && fabs(pitch_rate) <= 0.08 &&
                    fabs(yaw_rate) <= 0.20 && fabs(cmd_yaw) <= 0.05 &&
                    fabs(st->leg_u_filt - req->cmd_leg_u) <= 0.01;
                if (settled) {
                    st->still_time_s += dt_s;
                    if (st->still_time_s >= 0.80 && params->lqr_k_theta_nm_per_rad > 1.0) {
                        double trim_rate = (params->lqr_k_pos_nm_per_m * st->wheel_pos_m) /
                                           (params->lqr_k_theta_nm_per_rad * 3.0);
                        trim_rate = ns_clamp(trim_rate, -0.008, 0.008);
                        st->online_trim_rad = ns_clamp(st->online_trim_rad - trim_rate * dt_s,
                                                       -0.0873, 0.0873);
                    }
                } else {
                    st->still_time_s = 0.0;
                }
            }
        } else {
            st->vel_ref_mps = 0.0;
            st->stop_left_ms = 0U;
            st->stop_still_ms = 0U;
        }
        out->wheel_pos_m = st->wheel_pos_m;

        /* Continuous smooth LQR + mild swing brake only on very fast swings (>20 deg/s) */
        double pitch_ctrl_rad = ns_clamp(pitch_err_rad, -0.16, 0.16); /* +/-9.2 deg */
        double swing_boost = 1.0 + ns_clamp((fabs(st->pitch_rate_filt_rads) - 0.35) / 1.00, 0.0, 0.8);
        const double pitch_nm = params->lqr_k_theta_nm_per_rad * h_scale_th * pitch_ctrl_rad;
        const double rate_nm = params->lqr_k_dtheta_nm_per_rads * h_scale_dth *
                               swing_boost * st->pitch_rate_filt_rads;
        const double motion_nm = params->lqr_k_vel_nm_per_mps * (out->wheel_vel_mps - st->vel_ref_mps) +
                                 params->lqr_k_pos_nm_per_m * st->wheel_pos_m;
        tau_bal_nm = pitch_nm + rate_nm + ns_recovery_motion(pitch_err_rad, pitch_nm, motion_nm);
        {
            /* Track-width ~0.39 m: synchronize differential wheel speed to commanded yaw rate */
            double yaw_max_nm = 0.55 * params->wheel_kt_nm_per_a * params->wheel_max_current_a;
            double v_diff_err = (v_right_mps - v_left_mps) - (cmd_yaw * 0.39);
            double tau_sync_nm = -2.20 * v_diff_err;
            tau_yaw_nm = ns_clamp(params->yaw_damping_nm_per_rads * (cmd_yaw - yaw_rate) + tau_sync_nm,
                                  -yaw_max_nm, yaw_max_nm);
            /* A slow right wheel can lag even with current tracking. Take
             * a small share from the left only during uncommanded creep.
             * Keep common torque unchanged and never reverse the left wheel. */
            if (st->active_mode == NS_RUN_MODE_BALANCE && out->mode_elapsed_ms >= 1200U &&
                !driving && cmd_yaw == 0.0 && fabs(yaw_rate) < 0.20 &&
                fabs(st->leg_u_filt - req->cmd_leg_u) < 0.01 &&
                fabs(pitch_err_rad) < 0.055 && fabs(pitch_rate) < 0.18 &&
                fabs(v_left_mps) < 0.10 && fabs(v_right_mps) < 0.025 &&
                fabs(v_left_mps) > fabs(v_right_mps) && tau_bal_nm * v_left_mps > 0.0 &&
                tau_bal_nm * tau_yaw_nm > 0.0 && fabs(tau_yaw_nm) < fabs(tau_bal_nm)) {
                double room = 0.5 * (fabs(tau_bal_nm) - fabs(tau_yaw_nm));
                double cap = ns_clamp(room, 0.0, 0.030);
                double fade = 1.0 - fabs(v_right_mps) / 0.025;
                double shift = ns_clamp(-0.6 * v_diff_err, -cap, cap) * fade;
                tau_yaw_nm = ns_clamp(tau_yaw_nm + shift, -yaw_max_nm, yaw_max_nm);
            }
        }
        const double assist = ns_hold_assist(st, out, req, dt_s, yaw_rate,
                                             v_left_mps, v_right_mps, tau_bal_nm);
        out->hold_assist_mnm = (int16_t)(assist * 1000.0);
        tau_bal_nm += assist;
    }

    out->wheel_preview_amps[0] = ns_clamp((tau_bal_nm - tau_yaw_nm) / params->wheel_kt_nm_per_a,
                                          -params->wheel_max_current_a, params->wheel_max_current_a);
    out->wheel_preview_amps[1] = ns_clamp((tau_bal_nm + tau_yaw_nm) / params->wheel_kt_nm_per_a,
                                          -params->wheel_max_current_a, params->wheel_max_current_a);

    /* Compute raw MIT target position for each hip (piecewise 140 -> 230 -> 285 mm safe max, 17.06 mm back-shift) */
    {
        /* 230 mm mid stance & 285 mm tall safe stance (avoids 320 mm straight-knee singularity loss of control) */
        static const double k_hip_mid_sw_deg[4] = { -87.49, -51.22, -86.95, -51.23 };
        static const double k_hip_max_sw_deg[4] = { -79.50, -61.50, -79.50, -61.50 };
        double alpha = 1.0;
        if (st->hip_ramp_latched && params->hip_ramp_ms > 0U) {
            alpha = ns_clamp(((double)out->mode_elapsed_ms) / ((double)params->hip_ramp_ms), 0.0, 1.0);
        }
        for (i = 0U; i < 4U; ++i) {
            const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
            double h_target_deg;
            if (st->leg_u_filt <= 0.5) {
                double t = st->leg_u_filt * 2.0;
                h_target_deg = params->hip_stand_target_sw_deg[i] +
                               t * (k_hip_mid_sw_deg[i] - params->hip_stand_target_sw_deg[i]);
            } else {
                double t = (st->leg_u_filt - 0.5) * 2.0;
                h_target_deg = k_hip_mid_sw_deg[i] +
                               t * (k_hip_max_sw_deg[i] - k_hip_mid_sw_deg[i]);
            }
            /* Same low rear pose observed with @H=-13.4 and ready=250.
             * Do not reuse the initial front launch as a rear ramp origin. */
            static const double retry_offset_deg[4] = {-5.50,-5.05,-5.55,-5.32};
            const double staged_deg = h_target_deg + rear_fraction *
                (st->rear_retry ? retry_offset_deg[i] : st->hip_ramp_start_sw_deg[i] - h_target_deg);
            const double desired_sw_deg = st->hip_ramp_latched
                ? st->hip_ramp_start_sw_deg[i] + alpha * (staged_deg - st->hip_ramp_start_sw_deg[i])
                : staged_deg;
            double err_sw_rad = (desired_sw_deg - out->hip_meas_sw_deg[i]) * NS_DEG_TO_RAD;
            double cur_raw_rad = cd->seen_valid_state ? cd->last_damiao.position_rad : params->hip_zero_320_rad[i];
            /* Target raw angle anchored continuously to current motor raw domain (never jumps 2*pi!) */
            out->hip_target_sw_deg[i] = desired_sw_deg;
            if (st->active_mode == NS_RUN_MODE_HIP_HOLD)
                st->last_hold_target_deg[i] = desired_sw_deg;
            out->hip_preview_raw_pos_rad[i] =
                cur_raw_rad + ((double)params->hip_cmd_sign[i]) * err_sw_rad;
        }
    }

    /* 4. Populate actual actuator outputs strictly by active_mode */
    if (st->active_mode == NS_RUN_MODE_PREVIEW) {
        /* 0 torque, hips stay disabled (polled via 0xFD), wheels 0 A */
        out->wheel_out_amps[0] = 0.0;
        out->wheel_out_amps[1] = 0.0;
    } else if (st->active_mode == NS_RUN_MODE_AXIS_VERIFY) {
        double dir = (req->axis_verify_dir >= 0) ? 1.0 : -1.0;
        if (req->axis_verify_channel == NS_CH_W1) {
            out->wheel_out_amps[0] = dir * ns_clamp(params->axis_test_wheel_amps, 0.0, 3.0);
        } else if (req->axis_verify_channel == NS_CH_W2) {
            out->wheel_out_amps[1] = dir * ns_clamp(params->axis_test_wheel_amps, 0.0, 3.0);
        } else if (req->axis_verify_channel >= NS_CH_J3 && req->axis_verify_channel <= NS_CH_J6) {
            uint32_t hi = (uint32_t)(req->axis_verify_channel - NS_CH_J3);
            double tq = dir * ns_clamp(params->axis_test_hip_torque_nm, 0.0, 3.5);
            out->hip_should_enable[hi] = true;
            out->hip_cmd_kp[hi] = 0.0;
            out->hip_cmd_kd[hi] = 0.5;
            out->hip_cmd_tff_nm[hi] = ((double)params->hip_cmd_sign[hi]) * tq;
        }
    } else if (st->active_mode == NS_RUN_MODE_HIP_HOLD || st->active_mode == NS_RUN_MODE_BALANCE) {
        /* Piecewise gravity feedforward: 140 mm (+6.50/-7.08) -> 230 mm (+4.65/-5.10) -> ~320 mm (+0.80/-0.80) */
        static const double k_hip_bias_low[4] = { 6.5003, -7.0776, 6.5045, -7.0811 };
        static const double k_hip_bias_mid[4] = { 4.6500, -5.1000, 4.6500, -5.1000 };
        static const double k_hip_bias_max[4] = { 0.8000, -0.8000, 0.8000, -0.8000 };
        double hip_ff_blend = (st->active_mode == NS_RUN_MODE_BALANCE)
                                  ? ns_clamp(((double)out->mode_elapsed_ms) / 400.0, 0.35, 1.0)
                                  : 0.35;
        for (i = 0U; i < 4U; ++i) {
            double bias_nm;
            if (st->leg_u_filt <= 0.5) {
                double t = st->leg_u_filt * 2.0;
                bias_nm = k_hip_bias_low[i] + t * (k_hip_bias_mid[i] - k_hip_bias_low[i]);
            } else {
                double t = (st->leg_u_filt - 0.5) * 2.0;
                bias_nm = k_hip_bias_mid[i] + t * (k_hip_bias_max[i] - k_hip_bias_mid[i]);
            }
            out->hip_should_enable[i] = true;
            out->hip_cmd_kp[i] = params->hip_kp;
            out->hip_cmd_kd[i] = params->hip_kd;
            out->hip_cmd_tff_nm[i] = ((double)params->hip_cmd_sign[i]) * (hip_ff_blend * bias_nm);
        }
        if (st->active_mode == NS_RUN_MODE_BALANCE) {
            /* Smooth 350 ms wheel current ramp (starting at 10%) for gentle, non-violent self-start */
            double w_lim = params->wheel_max_current_a *
                           ns_clamp(((double)out->mode_elapsed_ms) / 350.0, 0.10, 1.0);
            out->wheel_out_amps[0] = ns_clamp(out->wheel_preview_amps[0], -w_lim, w_lim);
            out->wheel_out_amps[1] = ns_clamp(out->wheel_preview_amps[1], -w_lim, w_lim);
            /* Sustained wheel saturation guard (0.80 s at >=95% limit -> latch stop, prevents wall-pushing) */
            if (fabs(out->wheel_out_amps[0]) >= 0.95 * params->wheel_max_current_a ||
                fabs(out->wheel_out_amps[1]) >= 0.95 * params->wheel_max_current_a) {
                st->sat_time_s += dt_s;
                if (st->sat_time_s >= 0.80) {
                    st->fault_latched = true;
                    st->latched_mask = NS_LOCK_OVERSPEED;
                    st->active_mode = NS_RUN_MODE_PREVIEW;
                    out->active_mode = NS_RUN_MODE_PREVIEW;
                    out->lock_reason_mask = NS_LOCK_OVERSPEED | NS_LOCK_FAULT_LATCHED;
                    out->wheel_out_amps[0] = 0.0;
                    out->wheel_out_amps[1] = 0.0;
                    for (i = 0U; i < 4U; ++i) out->hip_should_enable[i] = false;
                }
            } else {
                st->sat_time_s = 0.0;
            }
        }
    }

    /* Apply wheel command sign & convert to C620 raw int16 [-16384..+16384] */
    out->wheel_c620_raw_cmd[0] = ns_c620_amps_to_raw(
        ((double)params->wheel_cmd_sign[0]) * out->wheel_out_amps[0], params->wheel_max_current_a);
    out->wheel_c620_raw_cmd[1] = ns_c620_amps_to_raw(
        ((double)params->wheel_cmd_sign[1]) * out->wheel_out_amps[1], params->wheel_max_current_a);
}

const char *ns_run_mode_str(ns_run_mode_t m) {
    switch (m) {
        case NS_RUN_MODE_PREVIEW:     return "PREVIEW";
        case NS_RUN_MODE_AXIS_VERIFY: return "AXIS_VERIFY";
        case NS_RUN_MODE_HIP_HOLD:    return "HIP_HOLD";
        case NS_RUN_MODE_BALANCE:     return "BALANCE";
        default:                      return "UNKNOWN";
    }
}
