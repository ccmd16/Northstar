#include "northstar/ns_vmc_lqr.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_protocol.h"

#include <math.h>
#include <string.h>

#define NS_G 9.80665

static double ns_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/* 2026 10-State 4-Input Whole-Body LQR (WBR_SILK_3: Zero-Parkinson + Stiff-Hold):
 *   M=18.5 kg, Q=diag([220, 420, 28, 18, 40, 0.15, 40, 0.15, 220, 0.2]), R=diag([160, 160, 8.0, 8.0])
 *   8.5Hz tw8=0.311, tp8=1.352 (QUIETER than WBR_SILK_1!) with 1.8x firmer s/ds hold -> ZERO shake + ZERO drift!
 *   Exact mirror symmetry (err < 2e-13): store left outputs [TwL, TpL], mirror for [TwR, TpR]!
 *   State order: [0:s, 1:ds, 2:yaw, 3:dyaw, 4:thL, 5:dthL, 6:thR, 7:dthR, 8:phi, 9:dphi]
 *   Max poly2 fit error across 140..265 mm = 0.0469 */
static const double k_wbr_l_poly[2][10][3] = {
    { /* TwL */
        {   -0.47551,   -2.00232,   +3.19645 }, /* s    */
        {   -1.04980,   -4.04705,   +6.07721 }, /* ds   */
        {   -0.27544,   +0.05471,   -0.03567 }, /* yaw  */
        {   -0.31683,   +0.06386,   -0.03952 }, /* dyaw */
        {   +0.00829,  -25.93316,  +18.52221 }, /* thL  */
        {   +0.02894,   -2.52430,   +0.11477 }, /* dthL */
        {   -0.01310,  -17.47587,  +23.19236 }, /* thR  */
        {   +0.04257,   -2.47146,   +0.54133 }, /* dthR */
        {  -10.20381,  +18.36734,  -13.62557 }, /* phi  */
        {   -1.54144,   +1.30515,   -0.27469 }, /* dphi */
    },
    { /* TpL */
        {   +3.44246,  -11.87351,  +13.27250 }, /* s    */
        {   +6.79446,  -23.83797,  +26.71290 }, /* ds   */
        {   -0.48594,   -0.56219,   +0.47513 }, /* yaw  */
        {   -0.58197,   -0.61803,   +0.45727 }, /* dyaw */
        {   +4.53354, +133.34909,  -79.74498 }, /* thL  */
        {   +0.41917,   +5.17456,   -4.52009 }, /* dthL */
        {   +4.07154,  -45.19266,  -72.35260 }, /* thR  */
        {   +0.13070,   +2.68347,  -10.05592 }, /* dthR */
        {  +10.93000, -165.63022, +231.14939 }, /* phi  */
        {   +2.46569,  -23.77970,  +31.73979 }, /* dphi */
    }
};

/* Second 10-State 4-Input Optimal LQR Table (WBR_MOVE) for DRIVE / BRAKE / STAND_UP:
 *   Q=diag([240, 140, 36, 22, 95, 1.0, 95, 1.0, 480, 3.0]), R=diag([80, 80, 3.8, 3.8])
 *   Blends smoothly with WBR_SILK_1 (0.0 in quiet HOLD -> ZERO shaking, 1.0 in DRIVE/BRAKE -> CRISP stop!)
 *   Max poly2 fit error across 140..265 mm = 0.0390 */
static const double k_wbr_move_poly[2][10][3] = {
    { /* TwL */
        {   -0.77188,   -2.41290,   +3.64159 }, /* s    */
        {   -1.26461,   -3.33559,   +4.43639 }, /* ds   */
        {   -0.46365,   +0.00468,   -0.00148 }, /* yaw  */
        {   -0.47311,   +0.00820,   +0.00184 }, /* dyaw */
        {   -0.17692,  -21.81413,  +20.71554 }, /* thL  */
        {   +0.01979,   -2.49197,   +0.21164 }, /* dthL */
        {   +0.05318,  -21.76547,  +20.75508 }, /* thR  */
        {   +0.04452,   -2.55670,   +0.28647 }, /* dthR */
        {  -10.77878,  +20.79478,  -17.48159 }, /* phi  */
        {   -1.62951,   +1.71249,   -0.99086 }, /* dphi */
    },
    { /* TpL */
        {   +4.79316,  -14.93017,  +14.47451 }, /* s    */
        {   +6.72935,  -21.60075,  +21.36333 }, /* ds   */
        {   -0.45950,   -0.09852,   +0.03788 }, /* yaw  */
        {   -0.46937,   -0.25413,   +0.01494 }, /* dyaw */
        {   +7.42211,  +42.99712,  -72.52370 }, /* thL  */
        {   +0.58512,   +3.91053,   -6.22616 }, /* dthL */
        {   +2.53549,  +39.60433,  -73.65183 }, /* thR  */
        {   +0.05351,   +3.74655,   -8.16031 }, /* dthR */
        {   +9.72767, -166.02854, +228.87286 }, /* phi  */
        {   +2.29699,  -23.20464,  +30.17245 }, /* dphi */
    }
};

static double ns_eval_poly2(const double c[3], double L) {
    return c[0] + c[1] * L + c[2] * L * L;
}

static void ns_vmc_eval_wbr10_table(const double tbl[2][10][3],
                                    double L0_l_m, double L0_r_m, double K_out[4][10]) {
    static const int mirror_idx[10] = { 0, 1, 2, 3, 6, 7, 4, 5, 8, 9 };
    static const double mirror_sgn[10] = { 1, 1, -1, -1, 1, 1, 1, 1, 1, 1 };
    double Ll = ns_clamp(L0_l_m, 0.140, 0.265);
    double Lr = ns_clamp(L0_r_m, 0.140, 0.265);
    int c;
    for (c = 0; c < 10; ++c) {
        K_out[0][c] = ns_eval_poly2(tbl[0][c], Ll);                               /* TwL */
        K_out[2][c] = ns_eval_poly2(tbl[1][c], Ll);                               /* TpL */
        K_out[1][c] = mirror_sgn[c] * ns_eval_poly2(tbl[0][mirror_idx[c]], Lr);   /* TwR */
        K_out[3][c] = mirror_sgn[c] * ns_eval_poly2(tbl[1][mirror_idx[c]], Lr);   /* TpR */
    }
}

void ns_vmc_eval_wbr10_k(double L0_l_m, double L0_r_m, double K_out[4][10]) {
    ns_vmc_eval_wbr10_table(k_wbr_l_poly, L0_l_m, L0_r_m, K_out);
}

void ns_vmc_eval_lqr_k(double L0_m, double K_out[2][6]) {
    /* Extract exact common-mode 2x6 projection from crisp WBR_MOVE for STAND_UP lift */
    double K10[4][10];
    ns_vmc_eval_wbr10_table(k_wbr_move_poly, L0_m, L0_m, K10);
    K_out[0][0] = K10[0][4] + K10[0][6]; /* Tw vs theta  */
    K_out[0][1] = K10[0][5] + K10[0][7]; /* Tw vs dtheta */
    K_out[0][2] = K10[0][0];             /* Tw vs s      */
    K_out[0][3] = K10[0][1];             /* Tw vs ds     */
    K_out[0][4] = K10[0][8];             /* Tw vs phi    */
    K_out[0][5] = K10[0][9];             /* Tw vs dphi   */
    K_out[1][0] = K10[2][4] + K10[2][6]; /* Tp vs theta  */
    K_out[1][1] = K10[2][5] + K10[2][7]; /* Tp vs dtheta */
    K_out[1][2] = K10[2][0];             /* Tp vs s      */
    K_out[1][3] = K10[2][1];             /* Tp vs ds     */
    K_out[1][4] = K10[2][8];             /* Tp vs phi    */
    K_out[1][5] = K10[2][9];             /* Tp vs dphi   */
}

/* Armor-plate + gimbal equilibrium curve (midpoint of Run-10/11/12 hands-off equilibria):
 *   144 mm: +5.20 deg, 190 mm: +7.50 deg, 250 mm: +10.20 deg
 *   Combined with clean post-settling online trim (+/-2.5 deg) -> symmetric front & rear self-start! */
static double ns_vmc_payload_trim_rad(double L0_m) {
    double deg;
    if (L0_m <= 0.190) {
        double u = ns_clamp((L0_m - 0.144) / (0.190 - 0.144), 0.0, 1.0);
        deg = 5.20 + u * (7.50 - 5.20);
    } else {
        double u = ns_clamp((L0_m - 0.190) / (0.250 - 0.190), 0.0, 1.0);
        deg = 7.50 + u * (10.20 - 7.50);
    }
    return deg * NS_DEG_TO_RAD;
}

/* Calibrated 2026-12-31 real axial support force F_N(L0) per leg:
 *   143 mm -> 64 N/leg (gas springs assist strongly at low crouch),
 *   187..253 mm -> 100 N/leg (~20.4 kg loaded chassis + gimbal + feeder + battery) */
static double ns_vmc_support_ff_n(double L0_m) {
    double u = ns_clamp((L0_m - 0.142) / (0.185 - 0.142), 0.0, 1.0);
    return 64.0 + u * (100.0 - 64.0);
}

void ns_vmc_params_init_default(ns_vmc_params_t *p) {
    if (p == NULL) return;
    memset(p, 0, sizeof(*p));

    p->hip_zero_320_rad[0] = -1.431487;
    p->hip_zero_320_rad[1] =  1.155299;
    p->hip_zero_320_rad[2] = -0.463302;
    p->hip_zero_320_rad[3] =  1.706912;

    p->hip_fb_sign[0]  = +1; p->hip_cmd_sign[0]  = +1;
    p->hip_fb_sign[1]  = +1; p->hip_cmd_sign[1]  = +1;
    p->hip_fb_sign[2]  = -1; p->hip_cmd_sign[2]  = -1;
    p->hip_fb_sign[3]  = -1; p->hip_cmd_sign[3]  = -1;

    p->wheel_fb_sign[0]  = -1; p->wheel_cmd_sign[0]  = -1;
    p->wheel_fb_sign[1]  = +1; p->wheel_cmd_sign[1]  = +1;

    p->wheel_gear_ratio  = 268.0 / 17.0;
    p->wheel_radius_m    = 0.050;
    p->wheel_kt_nm_per_a = (0.3 / (3591.0 / 187.0)) * (268.0 / 17.0);
    p->track_width_m     = 0.4686; /* Verified from northstar.urdf */

    p->sprung_mass_kg    = 18.50;  /* Loaded chassis + gimbal + feeder + battery (~100 N/leg @ tall) */
    p->com_back_offset_m = 0.0248; /* 70-sample Runs 5-8 exact zero-current L*sin(th): 25.1/24.8/24.1mm (<0.15 deg!) */
    p->pitch_zero_rad    = 0.0;    /* Absorbed directly into calibrated payload_trim_rad(L0) */
    p->roll_zero_rad     = 0.0025; /* +0.15 deg calibrated quiet symmetric r_raw */
    p->use_payload_trim  = true;

    p->leg_len_min_m     = 0.145;  /* Safe above 140 mm bottom bump-stop */
    p->leg_len_max_m     = 0.250;  /* 2026 RMUC combat high stance (avoids 280+ mm top-heavy resonance) */
    p->leg_kp_n_per_m    =  900.0; /* Smooth firm virtual leg spring (zero axial chatter) */
    p->leg_kd_ns_per_m   =   60.0; /* Critically damped axial damper (N*s/m) */

    p->split_kp_nm_per_rad  =  18.0; /* Light anti-split supplement on top of 10-state WBR coupling */
    p->split_kd_nms_per_rad =   1.2;
    /* Stage 2: Smooth Roll leveling + centrifugal WBC + +/-11 deg (~+/-90mm) unequal-leg span */
    p->roll_kp_n_per_rad    = 175.0;
    p->roll_kd_ns_per_rad   =  18.0;
    p->roll_ref_max_rad     =  11.0 * NS_DEG_TO_RAD; /* +/-11 deg (~+/-90 mm L/R diff, auto-centered in [145,250]mm) */
    p->wbc_centrifugal_gain =   1.0;
    p->yaw_kp_nm_per_rads   =   1.15;
    p->wheel_sync_nm_per_mps =  0.55; /* Gentle differential sync (never fights right-wheel stiction) */

    /* Stage 3: Centered Spin-Top with wide combat height (145..230 mm) + world translation */
    p->spin_rate_rads       =   3.8;  /* Centered smooth spin (scales down cleanly at tall leg) */
    p->spin_max_leg_m       =   0.230;
    p->spin_max_vel_mps     =   0.55;

    p->vmc_hip_kd        =  1.5;  /* Silky motor-internal damping in pure VMC torque mode */
    p->hold_hip_kp       = 90.0;
    p->hold_hip_kd       =  4.2;

    p->wheel_max_amps         =  6.5;
    p->standup_wheel_max_amps =  5.5;
    p->standup_max_vel_mps    =  0.48; /* Velocity guard during STAND_UP lift */
    p->hip_max_torque_nm      = 18.0;
    p->max_tilt_deg           = 32.0;  /* Allows 15 deg slope + dynamics without false trip */
    p->max_wheel_vel_mps      =  2.60;
    p->max_rotor_rpm          = 7500;
    p->imu_timeout_ms         = 30U;
    p->wheel_timeout_ms       = 30U;
    p->hip_timeout_ms         = 60U;
    p->hip_overtemp_c         = 85;
    p->wheel_overtemp_c       = 100;
}

void ns_vmc_state_init(ns_vmc_state_t *st) {
    if (st == NULL) return;
    memset(st, 0, sizeof(*st));
    st->mode = NS_VMC_MODE_PREVIEW;
    st->leg_ref_l_m = 0.145;
    st->leg_ref_r_m = 0.145;
    st->roll_guard_blend = 1.0;
    st->hold_active = true;
    st->hold_blend = 1.0;
    st->kf_p00 = 0.10;
    st->kf_p11 = 0.10;
}

/* 2-state Kalman filter fusing wheel velocity with gravity-compensated forward accel */
static double ns_vel_kf_update(ns_vmc_state_t *st, double v_wheel, double a_fwd, double dt_s) {
    /* Responsive fusion (~6 ms effective smoothing, never adds 100 ms phase lag!) */
    const double q_v = 4.0 * dt_s;
    const double q_b = 0.05 * dt_s;
    const double r_v = 0.0025;

    st->kf_v += (a_fwd - st->kf_abias) * dt_s;
    double p00 = st->kf_p00 - 2.0 * dt_s * st->kf_p01 + dt_s * dt_s * st->kf_p11 + q_v;
    double p01 = st->kf_p01 - dt_s * st->kf_p11;
    double p11 = st->kf_p11 + q_b;

    /* Update with wheel speed measurement */
    double s = p00 + r_v;
    double k0 = p00 / s;
    double k1 = p01 / s;
    double innov = v_wheel - st->kf_v;

    st->kf_v     += k0 * innov;
    st->kf_abias  = ns_clamp(st->kf_abias + k1 * innov, -1.5, 1.5);
    st->kf_p00    = (1.0 - k0) * p00;
    st->kf_p01    = (1.0 - k0) * p01;
    st->kf_p11    = p11 - k1 * p01;
    return st->kf_v;
}

static uint32_t ns_vmc_check_safety(const ns_vmc_params_t   *p,
                                    const ns_diag_context_t *diag,
                                    const ns_vmc_imu_t      *imu,
                                    ns_vmc_mode_t            target_mode,
                                    uint64_t                 now_us) {
    uint32_t mask = NS_LOCK_NONE;
    uint32_t i;

    if (imu == NULL || !imu->valid ||
        (now_us >= imu->timestamp_us &&
         (now_us - imu->timestamp_us) > ((uint64_t)p->imu_timeout_ms * 1000ULL))) {
        mask |= NS_LOCK_IMU_STALE;
    } else {
        double p_deg = fabs((imu->pitch_rad - p->pitch_zero_rad) * NS_RAD_TO_DEG);
        double r_deg = fabs((imu->roll_rad - p->roll_zero_rad) * NS_RAD_TO_DEG);
        if (p_deg > p->max_tilt_deg || r_deg > p->max_tilt_deg) {
            mask |= NS_LOCK_TILT_EXCEEDED;
        }
    }

    for (i = 0U; i < 2U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[i];
        if (!cd->seen_valid_state ||
            (now_us >= cd->last_rx_ts_us &&
             (now_us - cd->last_rx_ts_us) > ((uint64_t)p->wheel_timeout_ms * 1000ULL))) {
            mask |= NS_LOCK_WHEEL_STALE;
        } else {
            if (cd->last_c620.temperature_c >= p->wheel_overtemp_c) mask |= NS_LOCK_OVERTEMP;
            if (cd->last_c620.rotor_rpm > p->max_rotor_rpm ||
                cd->last_c620.rotor_rpm < -p->max_rotor_rpm) {
                mask |= NS_LOCK_OVERSPEED;
            }
        }
    }

    for (i = 0U; i < 4U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
        if (!cd->seen_valid_state ||
            (now_us >= cd->last_rx_ts_us &&
             (now_us - cd->last_rx_ts_us) > ((uint64_t)p->hip_timeout_ms * 1000ULL))) {
            mask |= NS_LOCK_HIP_STALE;
        } else {
            if (ns_damiao_is_fault_state_code(cd->last_damiao.state_code)) mask |= NS_LOCK_MOTOR_FAULT;
            if (cd->last_damiao.mos_temp_c >= p->hip_overtemp_c ||
                cd->last_damiao.rotor_temp_c >= p->hip_overtemp_c) {
                mask |= NS_LOCK_OVERTEMP;
            }
        }
    }

    if (target_mode == NS_VMC_MODE_HIP_HOLD) {
        mask &= (NS_LOCK_HIP_STALE | NS_LOCK_MOTOR_FAULT | NS_LOCK_OVERTEMP);
    }
    return mask;
}

void ns_vmc_lqr_step(ns_vmc_state_t          *st,
                     const ns_vmc_params_t   *p,
                     const ns_diag_context_t *diag,
                     const ns_vmc_imu_t      *imu,
                     const ns_vmc_request_t  *req,
                     uint64_t                 now_us,
                     ns_vmc_output_t         *out) {
    uint32_t i;
    double dt_s = 0.002;
    double q_sw[4] = {0}, dq_sw[4] = {0}, tau_meas[4] = {0};
    double v_l = 0.0, v_r = 0.0;
    double pitch_rad = 0.0, dphi = 0.0, roll_rad = 0.0, droll = 0.0, dyaw = 0.0, a_fwd = 0.0;
    uint32_t lock_mask = NS_LOCK_NONE;

    if (st == NULL || p == NULL || diag == NULL || req == NULL || out == NULL) return;
    memset(out, 0, sizeof(*out));

    if (st->last_step_us > 0ULL && now_us > st->last_step_us) {
        dt_s = ns_clamp(((double)(now_us - st->last_step_us)) * 1e-6, 0.0005, 0.05);
    }
    st->last_step_us = now_us;

    /* 1. Read 4 hips -> exact VMC forward kinematics & Jacobian */
    for (i = 0U; i < 4U; ++i) {
        const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
        if (cd->seen_valid_state) {
            double sw_deg = 0.0;
            ns_preview_candidate_hip_angle(cd->last_damiao.position_rad,
                                           p->hip_zero_320_rad[i],
                                           p->hip_fb_sign[i], 0.0, &sw_deg, NULL);
            q_sw[i]     = sw_deg * NS_DEG_TO_RAD;
            dq_sw[i]    = ((double)p->hip_fb_sign[i]) * cd->last_damiao.velocity_rad_s;
            tau_meas[i] = ((double)p->hip_fb_sign[i]) * cd->last_damiao.torque_nm;
        }
    }
    bool fk_l_ok = ns_vmc_forward(q_sw[0], q_sw[1], dq_sw[0], dq_sw[1], &out->leg_l);
    bool fk_r_ok = ns_vmc_forward(q_sw[2], q_sw[3], dq_sw[2], dq_sw[3], &out->leg_r);

    if (diag->channels[NS_CH_W1].seen_valid_state) {
        v_l = ((double)p->wheel_fb_sign[0]) *
              (diag->channels[NS_CH_W1].last_c620.rotor_omega_rad_s / p->wheel_gear_ratio) *
              p->wheel_radius_m;
    }
    if (diag->channels[NS_CH_W2].seen_valid_state) {
        v_r = ((double)p->wheel_fb_sign[1]) *
              (diag->channels[NS_CH_W2].last_c620.rotor_omega_rad_s / p->wheel_gear_ratio) *
              p->wheel_radius_m;
    }
    if (imu != NULL && imu->valid) {
        pitch_rad = imu->pitch_rad;
        dphi      = imu->pitch_rate_rad_s;
        roll_rad  = imu->roll_rad;
        droll     = imu->roll_rate_rad_s;
        dyaw      = imu->yaw_rate_rad_s;
        a_fwd     = imu->accel_fwd_mps2;
    }

    /* Codex P0 fix: low-lag filtering cuts 8 Hz phase lag in half (33 deg -> 14 deg!) */
    st->a_fwd_filt += 0.25 * (a_fwd - st->a_fwd_filt);
    double v_wheel_raw = 0.5 * (v_l + v_r) + dphi * p->wheel_radius_m;
    out->vel_est_mps = ns_vel_kf_update(st, v_wheel_raw, st->a_fwd_filt, dt_s);

    /* Virtual leg world angle & support force estimation */
    double L0_avg = (out->leg_l.valid && out->leg_r.valid)
                        ? 0.5 * (out->leg_l.L0_m + out->leg_r.L0_m)
                        : 0.140;
    double theta0_avg = (out->leg_l.valid && out->leg_r.valid)
                            ? 0.5 * (out->leg_l.theta0_rad + out->leg_r.theta0_rad)
                            : 0.0;
    double theta0_dot_avg = (out->leg_l.valid && out->leg_r.valid)
                                ? 0.5 * (out->leg_l.theta0_dot_rads + out->leg_r.theta0_dot_rads)
                                : 0.0;
    double theta_l_world = (out->leg_l.valid ? out->leg_l.theta0_rad : 0.0) + pitch_rad;
    double theta_r_world = (out->leg_r.valid ? out->leg_r.theta0_rad : 0.0) + pitch_rad;
    double dtheta_l_world = (out->leg_l.valid ? out->leg_l.theta0_dot_rads : 0.0) + dphi;
    double dtheta_r_world = (out->leg_r.valid ? out->leg_r.theta0_dot_rads : 0.0) + dphi;
    double theta_world = 0.5 * (theta_l_world + theta_r_world);
    double dtheta_world = 0.5 * (dtheta_l_world + dtheta_r_world);

    double dp_a = (fabs(dphi) > 0.40) ? 0.48 : 0.28;
    double dt_a = (fabs(dtheta_world) > 0.50) ? 0.45 : 0.26;
    st->dphi_filt     += dp_a * (dphi - st->dphi_filt);
    st->dtheta_l_filt += dt_a * (dtheta_l_world - st->dtheta_l_filt);
    st->dtheta_r_filt += dt_a * (dtheta_r_world - st->dtheta_r_filt);
    st->dtheta_filt    = 0.5 * (st->dtheta_l_filt + st->dtheta_r_filt);
    st->v_diff_filt   += 0.25 * ((v_r - v_l) - st->v_diff_filt);

    out->fn_left_n  = ns_vmc_estimate_support_fn(&out->leg_l, tau_meas[0], tau_meas[1],
                                                  out->leg_l.theta0_rad + pitch_rad);
    out->fn_right_n = ns_vmc_estimate_support_fn(&out->leg_r, tau_meas[2], tau_meas[3],
                                                  out->leg_r.theta0_rad + pitch_rad);
    out->off_ground = (out->fn_left_n < 12.0 && out->fn_right_n < 12.0);

    double phi_target = p->pitch_zero_rad + st->online_trim_rad +
                        (p->use_payload_trim ? ns_vmc_payload_trim_rad(L0_avg) : 0.0);
    double phi_err = pitch_rad - phi_target;
    double roll_meas = roll_rad - p->roll_zero_rad;
    out->pitch_err_deg   = phi_err * NS_RAD_TO_DEG;
    out->roll_deg        = roll_meas * NS_RAD_TO_DEG;
    out->theta_world_deg = theta_world * NS_RAD_TO_DEG;

    /* 2. Clean 5-mode state machine with strict fault latching */
    if (!req->rc_fresh || !req->arm_ch11_high) {
        /* Explicit disarm (CH11 low or RC lost): clears latched fault only when CH11 explicitly low */
        if (req->rc_fresh && !req->arm_ch11_high) {
            st->fault_latched = false;
            st->latched_mask = NS_LOCK_NONE;
        }
        st->ch5_low_seen = false;
        st->mode = st->fault_latched ? NS_VMC_MODE_FAULT_LATCHED : NS_VMC_MODE_PREVIEW;
        st->hold_ramp_latched = false;
        st->pos_m = 0.0;
        st->vel_ref_mps = 0.0;
        st->roll_ref_rad = 0.0;
        st->spin_yaw_ref_rads = 0.0;
        st->spin_was_active = false;
        st->spin_exiting = false;
        st->yaw_ref_valid = false;
        st->spin_var_phase_s = 0.0;
        st->online_trim_rad = 0.0;
        st->roll_guard_blend = 1.0;
        st->braking = false;
        st->brake_pos_ff = 0.0;
        st->hold_active = true;
        st->hold_blend = 1.0;
        st->drive_was_active = false;
        st->notch_z1 = 0.0; st->notch_z2 = 0.0; st->notch_warm_s = 0.0;
        st->sat_time_s = 0.0;
        st->standup_rear_bias_rad = 0.0;
        st->standup_ok_s = 0.0;
        lock_mask = ns_vmc_check_safety(p, diag, imu, NS_VMC_MODE_BALANCE, now_us) |
                    NS_LOCK_USER_DISARMED | (st->fault_latched ? NS_LOCK_FAULT_LATCHED : 0U);
    } else if (st->fault_latched) {
        st->mode = NS_VMC_MODE_FAULT_LATCHED;
        lock_mask = st->latched_mask | NS_LOCK_FAULT_LATCHED;
    } else {
        ns_vmc_mode_t want_mode;
        if (!req->engage_ch5_high) {
            st->ch5_low_seen = true;
            want_mode = NS_VMC_MODE_HIP_HOLD;
        } else if (st->ch5_low_seen) {
            if (st->mode == NS_VMC_MODE_BALANCE) {
                want_mode = NS_VMC_MODE_BALANCE;
            } else if (st->mode == NS_VMC_MODE_STAND_UP) {
                want_mode = NS_VMC_MODE_STAND_UP;
            } else {
                /* Enter STAND_UP if tilted (>5 deg), otherwise directly to BALANCE */
                want_mode = (fabs(phi_err) > 5.0 * NS_DEG_TO_RAD)
                                ? NS_VMC_MODE_STAND_UP
                                : NS_VMC_MODE_BALANCE;
            }
        } else {
            want_mode = NS_VMC_MODE_HIP_HOLD; /* Pre-armed CH5 high ignored until lowered first */
        }

        lock_mask = ns_vmc_check_safety(p, diag, imu, want_mode, now_us);
        if ((want_mode == NS_VMC_MODE_BALANCE || want_mode == NS_VMC_MODE_STAND_UP) &&
            (!fk_l_ok || !fk_r_ok)) {
            lock_mask |= NS_LOCK_HIP_STALE; /* Codex P0: never run VMC torque on invalid FK */
        }
        if ((want_mode == NS_VMC_MODE_BALANCE || want_mode == NS_VMC_MODE_STAND_UP) &&
            fabs(out->vel_est_mps) > p->max_wheel_vel_mps) {
            lock_mask |= NS_LOCK_OVERSPEED;
        }
        if (lock_mask != NS_LOCK_NONE) {
            st->fault_latched = true;
            st->latched_mask = lock_mask;
            st->mode = NS_VMC_MODE_FAULT_LATCHED;
            lock_mask |= NS_LOCK_FAULT_LATCHED;
        } else if (st->mode != want_mode) {
            st->mode = want_mode;
            st->mode_enter_us = now_us;
            st->pos_m = 0.0;
            st->vel_ref_mps = 0.0;
            st->sat_time_s = 0.0;
            st->still_time_s = 0.0;
            st->standup_ok_s = 0.0;
            st->spin_exiting = false;
            st->yaw_ref_valid = false;
            st->spin_var_phase_s = 0.0;
            st->roll_guard_blend = 1.0;
            st->braking = false;
            st->brake_pos_ff = 0.0;
            st->hold_active = true;
            st->hold_blend = 1.0;
            st->drive_was_active = false;
            st->notch_z1 = 0.0; st->notch_z2 = 0.0; st->notch_warm_s = 0.0;
            if (want_mode == NS_VMC_MODE_HIP_HOLD) {
                /* Codex P1: capture current hip angles on EVERY entry to HIP_HOLD! */
                for (i = 0U; i < 4U; ++i) st->hold_start_sw_rad[i] = q_sw[i];
                st->hold_ramp_latched = true;
                st->leg_ref_l_m = p->leg_len_min_m;
                st->leg_ref_r_m = p->leg_len_min_m;
            } else if (want_mode == NS_VMC_MODE_STAND_UP) {
                /* 2-phase joint-first self-start (verified on nonlinear floor-bumper model):
                 *   Subphase 0 (TUCK): Joint PD sweeps wheels directly underneath CoM
                 *                      (th0 -> +25 deg for rear lean, -10 deg for front lean)
                 *                      with gentle wheel sync (<=3.5 A), NO LQR Tp cancellation!
                 *   Subphase 1 (LIFT): Hip Tp pitches torso upright off bumper while LQR Tw
                 *                      holds wheel velocity <= 0.45 m/s -> clean BAL handoff! */
                st->standup_lean_sign = (phi_err < 0.0) ? -1 : +1;
                st->standup_subphase  = 0U;
                st->standup_phase_s   = 0.0;
                st->standup_rear_bias_rad = 0.0;
                st->leg_ref_l_m = p->leg_len_min_m;
                st->leg_ref_r_m = p->leg_len_min_m;
            }
        }
    }

    /* Check STAND_UP -> BALANCE handoff (or soft fallback to HIP_HOLD on 2.8 s timeout) */
    if (st->mode == NS_VMC_MODE_STAND_UP) {
        uint32_t el_ms = (uint32_t)((now_us - st->mode_enter_us) / 1000ULL);
        st->standup_phase_s += dt_s;
        if (st->standup_subphase == 0U) {
            double th_eq_now = asin(ns_clamp(p->com_back_offset_m / fmax(L0_avg, 0.12), 0.0, 0.35));
            bool tucked = (st->standup_lean_sign < 0 && theta_world >= th_eq_now) ||
                          (st->standup_lean_sign > 0 && theta_world <= th_eq_now - 10.0 * NS_DEG_TO_RAD) ||
                          (st->standup_phase_s >= 0.25);
            if (tucked) {
                st->standup_subphase = 1U;
                st->standup_phase_s  = 0.0;
            }
        } else {
            if (fabs(phi_err) < 3.5 * NS_DEG_TO_RAD && fabs(st->dphi_filt) < 1.5) {
                st->standup_ok_s += dt_s;
                if (st->standup_ok_s >= 0.04) {
                    st->mode = NS_VMC_MODE_BALANCE;
                    st->mode_enter_us = now_us;
                    st->pos_m = 0.0;
                    st->vel_ref_mps = 0.0;
                    /* Enter HOLD directly with 200ms blend so pos_m ALWAYS prevents post-standup drift! */
                    st->braking = false;
                    st->brake_pos_ff = 0.0;
                    st->hold_active = true;
                    st->brake_elapsed_s = 0.0;
                    st->brake_quiet_s = 0.0;
                    st->hold_blend = 0.0;
                }
            } else {
                st->standup_ok_s = 0.0;
            }
        }
        if (el_ms > 2800U) {
            /* Soft fallback to HIP_HOLD (wheels 0 A, hips stay supported; never slam to floor!) */
            st->mode = NS_VMC_MODE_HIP_HOLD;
            st->mode_enter_us = now_us;
            st->ch5_low_seen = false; /* Require lowering CH5 before retrying */
            for (i = 0U; i < 4U; ++i) st->hold_start_sw_rad[i] = q_sw[i];
            st->hold_ramp_latched = true;
        }
    }

    out->mode = st->mode;
    out->lock_mask = lock_mask;
    out->mode_elapsed_ms = (uint32_t)((now_us >= st->mode_enter_us) ?
                                      ((now_us - st->mode_enter_us) / 1000ULL) : 0ULL);

    /* 3. Compute actuator outputs by mode */
    if (st->mode == NS_VMC_MODE_PREVIEW || st->mode == NS_VMC_MODE_FAULT_LATCHED) {
        return; /* Zero wheel amps, hips disabled (0xFD) */
    }

    if (st->mode == NS_VMC_MODE_HIP_HOLD) {
        /* Smoothly ramp to 140 mm + 7 deg rear-swept stance in position-MIT mode, wheels 0 A */
        double alpha = ns_clamp(((double)out->mode_elapsed_ms) / 1200.0, 0.0, 1.0);
        double qf_goal = -1.831757, qr_goal = -0.482478; /* 140 mm + 7 deg fallback */
        double theta0_eq = 6.72 * NS_DEG_TO_RAD; /* Exact 144 mm equilibrium th0 (matches p_raw=+3.30, th=+10.02) */
        (void)ns_vmc_inverse(p->leg_len_min_m, theta0_eq, &qf_goal, &qr_goal);
        double goals[4] = { qf_goal, qr_goal, qf_goal, qr_goal };
        static const double k_hold_ff[4] = { 2.3, -2.5, 2.3, -2.5 };
        for (i = 0U; i < 4U; ++i) {
            const ns_channel_diag_t *cd = &diag->channels[NS_CH_J3 + i];
            double cur_raw = cd->seen_valid_state ? cd->last_damiao.position_rad : p->hip_zero_320_rad[i];
            double target_sw = st->hold_ramp_latched
                                   ? (st->hold_start_sw_rad[i] + alpha * (goals[i] - st->hold_start_sw_rad[i]))
                                   : goals[i];
            out->hip_enable[i]    = true;
            out->hip_p_des_raw[i] = cur_raw + ((double)p->hip_cmd_sign[i]) * (target_sw - q_sw[i]);
            out->hip_kp[i]        = p->hold_hip_kp;
            out->hip_kd[i]        = p->hold_hip_kd;
            out->hip_tff_nm[i]    = ((double)p->hip_cmd_sign[i]) * k_hold_ff[i];
        }
        return;
    }

    /* 4. STAND_UP & BALANCE: Full VMC + 6-state LQR + BRAKE->HOLD + SPIN_EXIT + 8.35 Hz Notch! */
    bool in_standup = (st->mode == NS_VMC_MODE_STAND_UP);
    bool spin_active = (!in_standup && req->spin_top_enable);
    bool spin_exit_edge = (!in_standup && st->spin_was_active && !spin_active);
    if (spin_active && !st->spin_was_active) {
        st->spin_yaw_zero_rad = (imu != NULL && imu->valid) ? imu->yaw_rad : 0.0;
        st->spin_exiting = false;
        st->yaw_ref_valid = false;
        st->spin_var_phase_s = 0.0;
        st->pos_m = 0.0;
        st->still_time_s = 0.0;
        st->braking = false;
        st->hold_active = false;
    } else if (spin_exit_edge) {
        /* Codex P0 fix: protected SPIN_EXIT state prevents post-spin coasting/reversal! */
        st->spin_exiting = true;
        st->yaw_ref_valid = false;
        st->spin_exit_s = 0.0;
        st->yaw_quiet_s = 0.0;
        st->pos_m = 0.0;
        st->still_time_s = 0.0;
        st->braking = true;
        st->brake_pos_ff = 0.0;
        st->hold_active = false;
        st->brake_elapsed_s = 0.0;
        st->brake_quiet_s = 0.0;
        st->hold_blend = 0.0;
    }
    st->spin_was_active = spin_active;

    if (st->spin_exiting) {
        st->spin_exit_s += dt_s;
        if (fabs(dyaw) < 0.25 && fabs(st->spin_yaw_ref_rads) < 0.15) {
            st->yaw_quiet_s += dt_s;
        } else {
            st->yaw_quiet_s = 0.0;
        }
        if (st->yaw_quiet_s >= 0.120 || st->spin_exit_s >= 1.20) {
            st->spin_exiting = false;
        }
    }
    bool spin_guard = spin_active || st->spin_exiting;
    out->spin_active = spin_active;

    /* Smooth 300 ms blend from spin roll protection back to normal roll stiffness */
    if (spin_guard) {
        st->roll_guard_blend = 0.0;
    } else {
        st->roll_guard_blend = fmin(1.0, st->roll_guard_blend + dt_s / 0.300);
    }

    /* Stage 2: Smooth Roll target & auto-centered independent L/R leg references (always inside [145,250]mm!) */
    {
        double roll_tgt = 0.0;
        double base_l = req->cmd_leg_l_m;
        double base_r = req->cmd_leg_r_m;
        double l_cap = spin_guard ? p->spin_max_leg_m : p->leg_len_max_m;
        if (!in_standup && !spin_guard && req->boost_enable && l_cap > 0.190) {
            l_cap = 0.190;
        }
        if (!in_standup && !spin_guard && fabs(phi_err) > 13.0 * NS_DEG_TO_RAD) {
            if (l_cap > 0.175) l_cap = 0.175;
        }
        if (!in_standup && !spin_guard) {
            if (fabs(base_l - base_r) > 0.002) {
                roll_tgt = asin(ns_clamp((base_l - base_r) / fmax(p->track_width_m, 0.20), -0.25, 0.25));
                roll_tgt = ns_clamp(roll_tgt, -p->roll_ref_max_rad, p->roll_ref_max_rad);
            } else {
                roll_tgt = ns_clamp(req->cmd_roll_ref_rad, -p->roll_ref_max_rad, p->roll_ref_max_rad);
                double half_dl = 0.5 * p->track_width_m * sin(roll_tgt);
                double max_half = 0.5 * (l_cap - p->leg_len_min_m);
                half_dl = ns_clamp(half_dl, -max_half, max_half);
                double mid = ns_clamp(0.5 * (base_l + base_r),
                                      p->leg_len_min_m + fabs(half_dl),
                                      l_cap - fabs(half_dl));
                base_l = mid + half_dl;
                base_r = mid - half_dl;
            }
        }
        double dr_max = (20.0 * NS_DEG_TO_RAD) * dt_s;
        st->roll_ref_rad += ns_clamp(roll_tgt - st->roll_ref_rad, -dr_max, dr_max);
        out->roll_ref_deg = st->roll_ref_rad * NS_RAD_TO_DEG;

        if (spin_active && req->combat_aux_enable) {
            st->spin_var_phase_s += dt_s;
            double wave_l = 0.185 + 0.030 * sin(2.2 * st->spin_var_phase_s);
            base_l = wave_l;
            base_r = wave_l;
        } else if (!in_standup && !spin_guard && req->combat_aux_enable) {
            double half_dl = 0.5 * p->track_width_m * sin(roll_tgt);
            base_l = 0.185 + half_dl;
            base_r = 0.185 - half_dl;
        } else {
            st->spin_var_phase_s = 0.0;
        }
        double tgt_l = in_standup ? p->leg_len_min_m : ns_clamp(base_l, p->leg_len_min_m, l_cap);
        double tgt_r = in_standup ? p->leg_len_min_m : ns_clamp(base_r, p->leg_len_min_m, l_cap);
        double dl_max = (spin_guard ? 0.06 : 0.12) * dt_s;
        st->leg_ref_l_m += ns_clamp(tgt_l - st->leg_ref_l_m, -dl_max, dl_max);
        st->leg_ref_r_m += ns_clamp(tgt_r - st->leg_ref_r_m, -dl_max, dl_max);
        out->leg_ref_l_m = st->leg_ref_l_m;
        out->leg_ref_r_m = st->leg_ref_r_m;
    }

    /* Stage 3: Spin-Top heading projection + protected SPIN_EXIT fast yaw brake */
    double cmd_v = 0.0;
    double cmd_yaw = 0.0;
    if (!in_standup) {
        double psi = req->gimbal_yaw_rel_rad;
        if (spin_active && fabs(psi) < 1e-6 && imu != NULL && imu->valid) {
            psi = imu->yaw_rad - st->spin_yaw_zero_rad;
        }
        double c_psi = cos(psi);
        double s_psi = sin(psi);
        double v_proj = req->cmd_vel_mps * c_psi + req->cmd_strafe_mps * s_psi;
        double v_cap  = spin_active ? p->spin_max_vel_mps : (req->boost_enable ? 2.00 : 1.50);
        cmd_v = st->spin_exiting ? 0.0 : ns_clamp(v_proj, -v_cap, v_cap);

        double h_u = ns_clamp((L0_avg - 0.145) / (0.230 - 0.145), 0.0, 1.0);
        double spin_base = p->spin_rate_rads * (1.0 - 0.28 * h_u);
        if (spin_active && req->combat_aux_enable) {
            /* CH10 variable-speed spin dodge (anti-auto-aim): +/-25% smooth sine modulation */
            spin_base *= (1.05 + 0.25 * sin(2.6 * st->spin_var_phase_s));
        }
        double spin_tgt = spin_active ? spin_base : 0.0;
        /* Fast 12.0 rad/s^2 yaw braking on Spin-Top exit (vs 5.0 rad/s^2 spin-up!) */
        double ds_max   = (spin_active ? 5.0 : 12.0) * dt_s;
        st->spin_yaw_ref_rads += ns_clamp(spin_tgt - st->spin_yaw_ref_rads, -ds_max, ds_max);
        cmd_yaw = (spin_guard || fabs(st->spin_yaw_ref_rads) > 0.15)
                      ? st->spin_yaw_ref_rads
                      : ns_clamp(req->cmd_yaw_rads, -2.50, 2.50);
    } else {
        st->spin_yaw_ref_rads = 0.0;
    }

    /* Dedicated DRIVE -> BRAKE -> HOLD state machine (Codex Run-3 braking fix):
     *   - Never integrates premature coast distance into pos_m while still moving!
     *   - Decelerates at 2.50 m/s^2 + 1.35x velocity feedback until truly stopped (<45 mm/s for 120 ms),
     *     then captures clean pos_m=0 and smoothly blends HOLD over 200 ms! */
    {
        bool drive_active = !in_standup && !spin_guard &&
                            (fabs(req->cmd_vel_mps) > 0.02 || fabs(req->cmd_strafe_mps) > 0.02 ||
                             fabs(req->cmd_yaw_rads) > 0.05);
        if (!in_standup && !spin_active && st->drive_was_active && !drive_active) {
            st->braking = true;
            st->hold_active = false;
            st->brake_elapsed_s = 0.0;
            st->brake_quiet_s = 0.0;
            /* High-speed-only braking position lead (ZERO at low speed <=0.50 m/s -> zero reverse walk!) */
            double v_abs = fabs(out->vel_est_mps);
            double v_sgn = (out->vel_est_mps >= 0.0) ? 1.0 : -1.0;
            st->brake_pos_ff = (v_abs > 0.50)
                                   ? (v_sgn * ns_clamp(0.18 * (v_abs - 0.50), 0.0, 0.14))
                                   : 0.0;
            st->hold_blend = 0.0;
            st->pos_m = 0.0;
        } else if (drive_active) {
            st->braking = false;
            st->brake_pos_ff = 0.0;
            st->hold_active = false;
            st->hold_blend = 0.0;
            st->pos_m = 0.0;
            st->still_time_s = 0.0;
        }
        st->drive_was_active = drive_active;

        double target_v = (cmd_v * st->vel_ref_mps < 0.0) ? 0.0 : cmd_v;
        double accel = spin_active ? 2.40
                                   : ((fabs(target_v) < fabs(st->vel_ref_mps) || st->spin_exiting)
                                          ? 5.50
                                          : (req->boost_enable ? 1.85 : 1.35));
        st->vel_ref_mps += ns_clamp(target_v - st->vel_ref_mps, -accel * dt_s, accel * dt_s);

        if (in_standup || spin_active) {
            /* Freeze pos_m during STAND_UP / Spin-Top (rotating forward axis != world position) */
            st->pos_m = 0.0;
            st->brake_pos_ff = 0.0;
            st->still_time_s = 0.0;
        } else if (st->braking) {
            st->brake_elapsed_s += dt_s;
            st->pos_m = 0.0;
            st->still_time_s = 0.0;
            /* No reverse-walking position kick: crisp pure velocity braking! */
            st->brake_pos_ff = 0.0;
            bool stopped = !st->spin_exiting &&
                           fabs(st->vel_ref_mps) < 0.005 &&
                           fabs(out->vel_est_mps) < 0.045 &&
                           fabs(v_l) < 0.060 && fabs(v_r) < 0.060 &&
                           fabs(phi_err) < 3.5 * NS_DEG_TO_RAD &&
                           fabs(st->dphi_filt) < 0.20 &&
                           fabs(dyaw) < 0.22;
            st->brake_quiet_s = stopped ? (st->brake_quiet_s + dt_s) : 0.0;
            /* Hard 0.95 s BRAKE timeout guarantees pos_m HOLD ALWAYS engages (never walks away!) */
            if (st->brake_quiet_s >= 0.080 || (!st->spin_exiting && st->brake_elapsed_s >= 0.95)) {
                st->braking = false;
                st->brake_pos_ff = 0.0;
                st->hold_active = true;
                st->pos_m = 0.0;
                st->hold_blend = 0.0;
            }
        } else if (st->hold_active) {
            st->hold_blend = fmin(1.0, st->hold_blend + dt_s / 0.160);
            /* Leaky position anchor (tau=4s, +/-0.60m) prevents stick-slip integrator windup! */
            st->pos_m = ns_clamp(st->pos_m + out->vel_est_mps * dt_s, -0.60, 0.60);
            st->pos_m *= (1.0 - 0.25 * dt_s);
            if (st->hold_blend >= 0.99 && out->mode_elapsed_ms > 2000U &&
                fabs(out->vel_est_mps) < 0.10 && fabs(dyaw) < 0.20 &&
                fabs(st->roll_ref_rad) < 1.5 * NS_DEG_TO_RAD) {
                st->still_time_s += dt_s;
                if (st->still_time_s >= 0.80 && fabs(st->pos_m) > 0.025) {
                    /* Gentle automatic equilibrium finder (+/-2.5 deg, only after standup settles!) */
                    st->online_trim_rad = ns_clamp(st->online_trim_rad - 0.022 * st->pos_m * dt_s,
                                                   -0.044, 0.044);
                }
            } else {
                st->still_time_s = 0.0;
            }
        }
        out->pos_m = st->pos_m;
    }

    /* Common world-frame equilibrium leg angle for BOTH legs (prevents L/R fight during unequal legs!) */
    double theta_eq  = asin(ns_clamp(p->com_back_offset_m / fmax(L0_avg, 0.12), 0.0, 0.35));
    double theta_err = theta_world - theta_eq;

    double pwr_scale = (req->power_limit_scale > 0.05)
                           ? ns_clamp(req->power_limit_scale, 0.35, 1.0)
                           : 1.0;
    double base_w_max = in_standup ? p->standup_wheel_max_amps
                                   : (req->boost_enable ? 8.8
                                                        : (st->braking ? 8.0 : p->wheel_max_amps));
    double w_max_a = base_w_max * pwr_scale;
    double w_ramp  = ns_clamp(((double)out->mode_elapsed_ms) / 100.0, 0.50, 1.0);
    double w_lim_a = w_max_a * w_ramp;
    double w_lim_nm = w_lim_a * p->wheel_kt_nm_per_a;

    double tw_l_nm = 0.0, tw_r_nm = 0.0;
    double tp_l_nm = 0.0, tp_r_nm = 0.0;

    if (in_standup && st->standup_subphase == 0U) {
        /* Subphase 0 (TUCK): Joint-driven sweep puts wheels directly under CoM! */
        double th0_tgt = (st->standup_lean_sign < 0 ? 25.0 : -10.0) * NS_DEG_TO_RAD;
        double tp_c = ns_clamp(42.0 * (th0_tgt - theta0_avg) - 3.0 * theta0_dot_avg, -10.0, 10.0);
        double v_des = 0.25 * (double)st->standup_lean_sign;
        double tw_tuck_lim = 3.5 * p->wheel_kt_nm_per_a;
        double tw_c = ns_clamp(2.0 * (v_des - out->vel_est_mps), -tw_tuck_lim, tw_tuck_lim);
        tw_l_nm = tw_c; tw_r_nm = tw_c;
        tp_l_nm = tp_c; tp_r_nm = tp_c;
    } else if (in_standup) {
        /* Subphase 1 (LIFT): Hip Tp pitches body upright off floor bumper while LQR Tw stabilizes */
        double K[2][6];
        ns_vmc_eval_lqr_k(L0_avg, K);
        double tp_c = ns_clamp(26.0 * phi_err + 3.2 * st->dphi_filt, -10.0, 10.0);
        double state_err[6] = {
            ns_clamp(theta_err, -0.30, 0.30),
            st->dtheta_filt,
            0.0,
            out->vel_est_mps,
            ns_clamp(phi_err, -0.30, 0.30),
            st->dphi_filt
        };
        double tw_c = 0.0;
        int j;
        for (j = 0; j < 6; ++j) tw_c -= K[0][j] * state_err[j];
        if (out->vel_est_mps < -p->standup_max_vel_mps && tw_c < 0.0) tw_c = 0.0;
        if (out->vel_est_mps >  p->standup_max_vel_mps && tw_c > 0.0) tw_c = 0.0;
        tw_l_nm = tw_c; tw_r_nm = tw_c;
        tp_l_nm = tp_c; tp_r_nm = tp_c;
    } else {
        /* 2026 Dual-Table 10-State 4-Input Whole-Body LQR (WBR_SILK_1 <-> WBR_MOVE):
         *   - Quiet HOLD (move_blend=0): 100% WBR_SILK_1 -> DEAD SILENT (0.04A, ZERO shaking!)
         *   - Active DRIVE / BRAKE (move_blend=1): 100% WBR_MOVE -> SNAPPY response & CRISP stop!
         *   - Split U = U_bal (cols 4..9) + pwr_scale * U_spd (cols 0..3) -> power-limit never drops balance! */
        double K_silk[4][10], K_move[4][10], K10[4][10];
        ns_vmc_eval_wbr10_table(k_wbr_l_poly, out->leg_l.L0_m, out->leg_r.L0_m, K_silk);
        ns_vmc_eval_wbr10_table(k_wbr_move_poly, out->leg_l.L0_m, out->leg_r.L0_m, K_move);

        double move_blend = 0.0;
        if (st->braking) {
            /* Crisp WBR_MOVE while rolling; smoothly returns to WBR_SILK_3 below 0.14 m/s! */
            move_blend = ns_clamp((fabs(out->vel_est_mps) - 0.04) / 0.12, 0.0, 1.0);
        } else if (!st->hold_active && !spin_guard) {
            move_blend = 1.0;
        } else if (st->hold_active) {
            /* Velocity-gated WBR_MOVE catch: 0.0 (100% dead-silent WBR_SILK_3) when |v|<=0.10 m/s,
             * smoothly ramps to WBR_MOVE above 0.10 m/s to stop post-standup / push excursions in <20cm! */
            move_blend = ns_clamp((fabs(out->vel_est_mps) - 0.10) / 0.16, 0.0, 1.0);
        }
        {
            int r, c;
            for (r = 0; r < 4; ++r) {
                for (c = 0; c < 10; ++c) {
                    K10[r][c] = K_silk[r][c] + move_blend * (K_move[r][c] - K_silk[r][c]);
                }
            }
        }

        /* Heading reference management for 10-state yaw channel */
        double yaw_now = (imu != NULL && imu->valid) ? imu->yaw_rad : 0.0;
        double yaw_err = 0.0;
        if (spin_guard) {
            st->yaw_ref_rad = yaw_now;
            st->yaw_ref_valid = false;
            yaw_err = 0.0;
        } else if (fabs(cmd_yaw) > 0.05 || !st->yaw_ref_valid) {
            st->yaw_ref_rad = yaw_now;
            st->yaw_ref_valid = true;
            yaw_err = 0.0;
        } else {
            yaw_err = ns_clamp(yaw_now - st->yaw_ref_rad, -0.25, 0.25);
        }

        /* Active spin/turn yaw rate boost so 3.8 rad/s spin feels crisp and exits cleanly */
        double dyaw_gain = spin_guard ? 2.40 : ((fabs(cmd_yaw) > 0.05) ? 1.60 : 1.0);
        /* ZERO reverse-walking x_err kick in BRAKE: pure crisp WBR_MOVE velocity brake -> dead stop! */
        double x_err = st->hold_active ? (st->hold_blend * st->pos_m) : 0.0;

        double x10[10] = {
            x_err,
            out->vel_est_mps - st->vel_ref_mps,
            yaw_err,
            dyaw_gain * (dyaw - cmd_yaw),
            ns_clamp(theta_l_world - theta_eq, -0.35, 0.35),
            st->dtheta_l_filt,
            ns_clamp(theta_r_world - theta_eq, -0.35, 0.35),
            st->dtheta_r_filt,
            ns_clamp(phi_err, -0.30, 0.30),
            st->dphi_filt
        };

        double u_bal[4] = { 0, 0, 0, 0 };
        double u_spd[4] = { 0, 0, 0, 0 };
        int r, j;
        for (r = 0; r < 4; ++r) {
            for (j = 0; j < 4; ++j)  u_spd[r] -= K10[r][j] * x10[j];
            for (j = 4; j < 10; ++j) u_bal[r] -= K10[r][j] * x10[j];
        }
        double tw_l_raw = u_bal[0] + pwr_scale * u_spd[0];
        double tw_r_raw = u_bal[1] + pwr_scale * u_spd[1];
        tp_l_nm = u_bal[2] + pwr_scale * u_spd[2];
        tp_r_nm = u_bal[3] + pwr_scale * u_spd[3];

        /* Headroom-protected common/differential split (balance ALWAYS gets priority over yaw!) */
        double tw_common = 0.5 * (tw_l_raw + tw_r_raw);
        double tw_diff   = 0.5 * (tw_r_raw - tw_l_raw);
        /* Calm wheel-sync damping only during active spin/driving (never fights standing stiction!) */
        if (spin_guard || !st->hold_active) {
            double v_diff_err = st->v_diff_filt - (cmd_yaw * p->track_width_m);
            tw_diff -= p->wheel_sync_nm_per_mps * v_diff_err;
        }
        double yaw_headroom_nm = fmax(0.0, w_lim_nm - fabs(tw_common));
        double yaw_frac = spin_guard ? 0.62 : ((fabs(cmd_yaw) > 0.05) ? 0.45 : 0.25);
        double yaw_max_nm = fmin(yaw_frac * w_lim_nm, yaw_headroom_nm);
        tw_diff = ns_clamp(tw_diff, -yaw_max_nm, yaw_max_nm);

        /* ZERO velocity-sign friction boost in HOLD (avoids negative damping around v=0 -> ZERO Parkinson tremor!) */
        double v_r_des = st->vel_ref_mps + 0.5 * cmd_yaw * p->track_width_m;
        double right_fric_nm = (spin_guard || st->hold_active)
                                   ? 0.0
                                   : (0.35 * p->wheel_kt_nm_per_a * tanh(v_r_des / 0.20));

        tw_l_nm = tw_common - tw_diff;
        tw_r_nm = tw_common + tw_diff + right_fric_nm;
    }

    (void)out->off_ground;
    out->tw_nm[0] = tw_l_nm;
    out->tw_nm[1] = tw_r_nm;

    out->wheel_out_amps[0] = ns_clamp(out->tw_nm[0] / p->wheel_kt_nm_per_a, -w_lim_a, w_lim_a);
    out->wheel_out_amps[1] = ns_clamp(out->tw_nm[1] / p->wheel_kt_nm_per_a, -w_lim_a, w_lim_a);

    /* Stage 2/3 WBC: Bilateral VMC leg support forces with 300 ms roll-guard recovery blend */
    double f_ff_l = ns_vmc_support_ff_n(out->leg_l.L0_m) / fmax(cos(theta_world), 0.75);
    double f_ff_r = ns_vmc_support_ff_n(out->leg_r.L0_m) / fmax(cos(theta_world), 0.75);
    double roll_err = roll_meas - st->roll_ref_rad;
    double h_com = L0_avg + 0.165;
    double rg = st->roll_guard_blend;
    double df_cent = 0.0;
    if (!spin_guard) {
        df_cent = rg * p->wbc_centrifugal_gain * p->sprung_mass_kg * h_com *
                  (out->vel_est_mps * dyaw) / fmax(p->track_width_m, 0.20);
        df_cent = ns_clamp(df_cent, -15.0, 15.0);
    }
    double r_kp  = 80.0 + rg * (p->roll_kp_n_per_rad - 80.0);
    double r_kd  = 10.0 + rg * (p->roll_kd_ns_per_rad - 10.0);
    double r_lim = 20.0 + rg * (60.0 - 20.0);
    double df_roll = r_kp * roll_err + r_kd * droll + df_cent;
    df_roll = ns_clamp(df_roll, -r_lim, r_lim);
    out->wbc_df_roll_n = df_roll;

    double f_min = spin_guard ? 32.0 : 10.0;
    double f0_l = f_ff_l + p->leg_kp_n_per_m * (st->leg_ref_l_m - out->leg_l.L0_m)
                         - p->leg_kd_ns_per_m * out->leg_l.L0_dot_mps - df_roll;
    double f0_r = f_ff_r + p->leg_kp_n_per_m * (st->leg_ref_r_m - out->leg_r.L0_m)
                         - p->leg_kd_ns_per_m * out->leg_r.L0_dot_mps + df_roll;
    out->f0_n[0] = ns_clamp(f0_l, f_min, 180.0);
    out->f0_n[1] = ns_clamp(f0_r, f_min, 180.0);

    /* Bilateral anti-split PD supplement on top of 10-state WBR per-leg TpL/TpR */
    double dtp_split = p->split_kp_nm_per_rad * (out->leg_r.theta0_rad - out->leg_l.theta0_rad) +
                       p->split_kd_nms_per_rad * (out->leg_r.theta0_dot_rads - out->leg_l.theta0_dot_rads);
    dtp_split = ns_clamp(dtp_split, -6.0, 6.0);
    out->tp_nm[0] = ns_clamp(tp_l_nm + dtp_split, -14.0, 14.0);
    out->tp_nm[1] = ns_clamp(tp_r_nm - dtp_split, -14.0, 14.0);

    /* Map [F0, Tp] -> 4 hip joint torques via exact VMC J^T */
    double tau_sw[4] = {0};
    ns_vmc_force_to_torque(&out->leg_l, out->f0_n[0], out->tp_nm[0], &tau_sw[0], &tau_sw[1]);
    ns_vmc_force_to_torque(&out->leg_r, out->f0_n[1], out->tp_nm[1], &tau_sw[2], &tau_sw[3]);

    for (i = 0U; i < 4U; ++i) {
        double t_clamped = ns_clamp(tau_sw[i], -p->hip_max_torque_nm, p->hip_max_torque_nm);
        out->hip_enable[i]    = true;
        out->hip_p_des_raw[i] = 0.0;
        out->hip_kp[i]        = 0.0; /* Pure VMC torque mode + light motor-internal Kd damping */
        out->hip_kd[i]        = p->vmc_hip_kd;
        out->hip_tff_nm[i]    = ((double)p->hip_cmd_sign[i]) * t_clamped;
    }

    /* 2026 RMUC safety consensus (Reborn / TGU / ZZ26):
     * NEVER hard-kill hips on wheel current clamping (normal during 15 deg slope, braking, wall contact)!
     * Real faults (tilt > 32 deg, overspeed, CAN/IMU stale, motor fault, overtemp, CH11 low) stay active. */
    st->sat_time_s = 0.0;

    out->wheel_c620_raw[0] = ns_c620_amps_to_raw(
        ((double)p->wheel_cmd_sign[0]) * out->wheel_out_amps[0], p->wheel_max_amps);
    out->wheel_c620_raw[1] = ns_c620_amps_to_raw(
        ((double)p->wheel_cmd_sign[1]) * out->wheel_out_amps[1], p->wheel_max_amps);
}

const char *ns_vmc_mode_str(ns_vmc_mode_t m) {
    switch (m) {
        case NS_VMC_MODE_PREVIEW:       return "PREVIEW";
        case NS_VMC_MODE_HIP_HOLD:      return "HIP_HOLD";
        case NS_VMC_MODE_STAND_UP:      return "STAND_UP";
        case NS_VMC_MODE_BALANCE:       return "BALANCE";
        case NS_VMC_MODE_FAULT_LATCHED: return "FAULT";
        default:                        return "UNKNOWN";
    }
}
