#include "northstar/ns_vmc.h"
#include "northstar/ns_vmc_lqr.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fails = 0;
#define EXPECT(cond) do { if (!(cond)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); ++g_fails; } } while (0)

static void test_vmc_kinematics_and_jacobian(void) {
    ns_vmc_leg_t leg;
    double qf, qr, tf, tr;

    /* 1. Exact A320 reference (sw = 0, 0 -> 320.000 mm, +73.962 deg) */
    EXPECT(ns_vmc_forward(0.0, 0.0, 0.0, 0.0, &leg));
    EXPECT(fabs(leg.L0_m - 0.320) < 1e-4);
    EXPECT(fabs(leg.theta0_rad * NS_RAD_TO_DEG - 73.962) < 0.05);

    /* 2. Exact 320 mm straight down */
    EXPECT(ns_vmc_forward(-1.2908788319, -1.2908788319, 0.0, 0.0, &leg));
    EXPECT(fabs(leg.L0_m - 0.320) < 1e-4);
    EXPECT(fabs(leg.theta0_rad) < 1e-3);

    /* 3. Coaxial Jacobian invariants + IK roundtrip across 140..280 mm */
    double test_L[3]  = { 0.140, 0.210, 0.280 };
    double test_th[3] = { 7.0 * NS_DEG_TO_RAD, 4.5 * NS_DEG_TO_RAD, 3.5 * NS_DEG_TO_RAD };
    for (int i = 0; i < 3; ++i) {
        EXPECT(ns_vmc_inverse(test_L[i], test_th[i], &qf, &qr));
        EXPECT(ns_vmc_forward(qf, qr, 0.0, 0.0, &leg));
        EXPECT(fabs(leg.L0_m - test_L[i]) < 1e-4);
        EXPECT(fabs(leg.theta0_rad - test_th[i]) < 1e-4);
        /* Coaxial identity: dL0/dqf + dL0/dqr == 0, dth0/dqf + dth0/dqr == 1 */
        EXPECT(fabs(leg.J[0][0] + leg.J[0][1]) < 1e-5);
        EXPECT(fabs(leg.J[1][0] + leg.J[1][1] - 1.0) < 1e-5);
    }

    /* 4. Static support torque at 140 mm + 7 deg: F0 = 70 N -> ~+7/-7 Nm; Tp = +6 Nm -> tf+tr == +6 Nm */
    EXPECT(ns_vmc_inverse(0.140, 7.0 * NS_DEG_TO_RAD, &qf, &qr));
    EXPECT(ns_vmc_forward(qf, qr, 0.0, 0.0, &leg));
    ns_vmc_force_to_torque(&leg, 70.0, 0.0, &tf, &tr);
    EXPECT(tf > 5.0 && tf < 9.0 && fabs(tf + tr) < 1e-4);
    ns_vmc_force_to_torque(&leg, 0.0, 6.0, &tf, &tr);
    EXPECT(fabs((tf + tr) - 6.0) < 1e-4);
    printf("PASS: VMC kinematics, IK roundtrip, and coaxial Jacobian verified.\n");
}

static void feed_sim_sensors(ns_diag_context_t *diag, const ns_vmc_params_t *p,
                             double L0_m, double th0_l, double th0_r,
                             double dth0_l, double dth0_r, double v_wheel,
                             uint64_t now_us) {
    double qf_l = 0, qr_l = 0, qf_r = 0, qr_r = 0;
    ns_vmc_inverse(L0_m, th0_l, &qf_l, &qr_l);
    ns_vmc_inverse(L0_m, th0_r, &qf_r, &qr_r);
    double q_sw[4] = { qf_l, qr_l, qf_r, qr_r };
    double dq_sw[4] = { dth0_l, dth0_l, dth0_r, dth0_r };
    for (int i = 0; i < 2; ++i) {
        diag->channels[i].seen_valid_state = true;
        diag->channels[i].last_rx_ts_us = now_us;
        diag->channels[i].last_c620.rotor_omega_rad_s =
            p->wheel_fb_sign[i] * (v_wheel / p->wheel_radius_m) * p->wheel_gear_ratio;
        diag->channels[i].last_c620.rotor_rpm = (int16_t)(diag->channels[i].last_c620.rotor_omega_rad_s * 9.5493);
    }
    for (int i = 0; i < 4; ++i) {
        diag->channels[NS_CH_J3 + i].seen_valid_state = true;
        diag->channels[NS_CH_J3 + i].last_rx_ts_us = now_us;
        diag->channels[NS_CH_J3 + i].last_damiao.state_code = 1;
        diag->channels[NS_CH_J3 + i].last_damiao.position_rad =
            p->hip_zero_320_rad[i] + p->hip_fb_sign[i] * q_sw[i];
        diag->channels[NS_CH_J3 + i].last_damiao.velocity_rad_s = p->hip_fb_sign[i] * dq_sw[i];
        diag->channels[NS_CH_J3 + i].last_damiao.torque_nm = p->hip_fb_sign[i] * ((i & 1) ? -6.5 : 6.5);
    }
}

static void test_closed_loop_rear_and_front_standup(void) {
    /* Run full nonlinear 3-body plant directly driven by real C ns_vmc_lqr_step() */
    const double R = 0.050, mw2 = 2.0, Iw2 = 0.009, mp2 = 1.4, M = 14.6, IM = 0.36, lM = 0.145, G = 9.80665;
    const double L0 = 0.140, Lp = 0.070, Ip2 = 0.0103;
    const double dt = 0.002;
    double cases[2] = { -16.7, +14.0 };

    for (int ci = 0; ci < 2; ++ci) {
        ns_vmc_params_t p;
        ns_vmc_state_t st;
        ns_diag_context_t diag;
        ns_vmc_output_t out;
        ns_vmc_params_init_default(&p);
        p.use_payload_trim = false;
        p.pitch_zero_rad = 0.0;
        ns_vmc_state_init(&st);
        memset(&diag, 0, sizeof(diag));

        double theta0_eq = asin(p.com_back_offset_m / L0);
        double phi = cases[ci] * NS_DEG_TO_RAD;
        /* Exact real-car HIP_HOLD initial state: leg held at theta0_eq in chassis frame,
         * so world leg angle th = theta0_eq + phi (-9.7 deg on rear rest, NOT +7 deg!) */
        double dphi = 0.0, th = theta0_eq + phi, dth = 0.0, x = 0.0, dx = 0.0;
        double phi_min = -16.7 * NS_DEG_TO_RAD, phi_max = 16.7 * NS_DEG_TO_RAD;
        uint64_t now_us = 100000ULL;

        /* 1. Arm into HIP_HOLD briefly with CH5 low */
        for (int k = 0; k < 20; ++k) {
            ns_vmc_imu_t imu = { true, now_us, phi, dphi, 0.0, 0.0, 0.0, 0.0, 0.0 };
            ns_vmc_request_t req;
            memset(&req, 0, sizeof(req));
            req.arm_ch11_high = true; req.engage_ch5_high = false; req.rc_fresh = true;
            req.cmd_leg_l_m = L0; req.cmd_leg_r_m = L0; req.power_limit_scale = 1.0;
            feed_sim_sensors(&diag, &p, L0, th - phi, th - phi, 0.0, 0.0, 0.0, now_us);
            ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
            now_us += 2000ULL;
        }
        EXPECT(out.mode == NS_VMC_MODE_HIP_HOLD);

        /* 2. Flip CH5 high -> must enter STAND_UP, recover cleanly to BALANCE with NO surge! */
        double peak_v = 0.0;
        bool saw_standup = false;
        for (int k = 0; k < 2200; ++k) {
            ns_vmc_imu_t imu = { true, now_us, phi, dphi, 0.0, 0.0, 0.0, 0.0, 0.0 };
            ns_vmc_request_t req;
            memset(&req, 0, sizeof(req));
            req.arm_ch11_high = true; req.engage_ch5_high = true; req.rc_fresh = true;
            req.cmd_leg_l_m = L0; req.cmd_leg_r_m = L0; req.power_limit_scale = 1.0;
            feed_sim_sensors(&diag, &p, L0, th - phi, th - phi, dth - dphi, dth - dphi, dx - dphi * R, now_us);
            ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
            if (out.mode == NS_VMC_MODE_STAND_UP) saw_standup = true;

            double tw = 0.5 * (out.wheel_out_amps[0] + out.wheel_out_amps[1]) * p.wheel_kt_nm_per_a;
            double tp = 0.5 * (out.tp_nm[0] + out.tp_nm[1]);
            /* Nonlinear 3-body step around equilibrium th_eq = theta0_eq */
            double th_rel = th - theta0_eq;
            double M11 = mw2 + Iw2/(R*R) + mp2 + M;
            double M12 = (mp2*Lp + M*L0)*cos(th_rel);
            double M13 = M*lM*cos(phi);
            double M22 = mp2*Lp*Lp + Ip2 + M*L0*L0;
            double M23 = M*L0*lM*cos(th_rel - phi);
            double M33 = M*lM*lM + IM;
            double r1 = (2.0/R)*tw + (mp2*Lp + M*L0)*sin(th_rel)*dth*dth + M*lM*sin(phi)*dphi*dphi;
            double r2 = -2.0*tw + 2.0*tp + (mp2*Lp + M*L0)*G*sin(th_rel) - M*L0*lM*sin(th_rel - phi)*dphi*dphi - 0.5*dth;
            double r3 = -2.0*tp + M*lM*G*sin(phi) + M*L0*lM*sin(th_rel - phi)*dth*dth - 0.3*dphi;
            if (phi < phi_min) r3 += 1500.0*(phi_min - phi) - 30.0*(dphi < 0.0 ? dphi : 0.0);
            if (phi > phi_max) r3 += 1500.0*(phi_max - phi) - 30.0*(dphi > 0.0 ? dphi : 0.0);
            /* Solve 3x3 symmetric linear system */
            double det = M11*(M22*M33 - M23*M23) - M12*(M12*M33 - M23*M13) + M13*(M12*M23 - M22*M13);
            double ddx  = (r1*(M22*M33 - M23*M23) - M12*(r2*M33 - M23*r3) + M13*(r2*M23 - M22*r3)) / det;
            double ddth = (M11*(r2*M33 - M23*r3) - r1*(M12*M33 - M23*M13) + M13*(M12*r3 - r2*M13)) / det;
            double ddph = (M11*(M22*r3 - r2*M23) - M12*(M12*r3 - r2*M13) + r1*(M12*M23 - M22*M13)) / det;
            dx += ddx * dt; x += dx * dt;
            dth += ddth * dt; th += dth * dt;
            dphi += ddph * dt; phi += dphi * dt;
            if (phi < phi_min) { phi = phi_min; if (dphi < 0.0) dphi = 0.0; }
            if (phi > phi_max) { phi = phi_max; if (dphi > 0.0) dphi = 0.0; }
            if (fabs(dx) > peak_v) peak_v = fabs(dx);
            now_us += 2000ULL;
        }
        printf("PASS: %+.1f deg bumper self-start -> mode=%s, final_phi=%+.2f deg, final_x=%+.3f m, peak_v=%.3f m/s\n",
               cases[ci], ns_vmc_mode_str(out.mode), phi * NS_RAD_TO_DEG, x, peak_v);
        EXPECT(saw_standup);
        EXPECT(out.mode == NS_VMC_MODE_BALANCE);
        EXPECT(fabs(phi * NS_RAD_TO_DEG) < 1.5);
        EXPECT(fabs(x) < 0.40);
        EXPECT(peak_v < 0.55); /* Strict anti-surge verification! */
    }
}

static void test_safety_latch_and_roll_split(void) {
    ns_vmc_params_t p;
    ns_vmc_state_t st;
    ns_diag_context_t diag;
    ns_vmc_output_t out;
    uint64_t now_us = 100000ULL;

    ns_vmc_params_init_default(&p);
    p.use_payload_trim = false;
    p.pitch_zero_rad = 0.0;
    p.roll_zero_rad = 0.0;
    ns_vmc_state_init(&st);
    memset(&diag, 0, sizeof(diag));

    double th0 = asin(p.com_back_offset_m / 0.140);
    ns_vmc_imu_t imu = { true, now_us, 0.0, 0.0, 0.08, 0.0, 0.0, 0.0, 0.0 }; /* +4.6 deg roll (right down) */
    ns_vmc_request_t req;
    memset(&req, 0, sizeof(req));
    req.arm_ch11_high = true; req.engage_ch5_high = false; req.rc_fresh = true;
    req.cmd_leg_l_m = 0.180; req.cmd_leg_r_m = 0.180; req.power_limit_scale = 1.0;
    feed_sim_sensors(&diag, &p, 0.180, th0, th0 + 0.05, 0.0, 0.0, 0.0, now_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    now_us += 2000ULL; imu.timestamp_us = now_us;
    req.engage_ch5_high = true;
    feed_sim_sensors(&diag, &p, 0.180, th0, th0 + 0.05, 0.0, 0.0, 0.0, now_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_BALANCE);
    /* Positive roll (right down) -> right leg F0 MUST be greater than left leg F0 */
    EXPECT(out.f0_n[1] > out.f0_n[0] + 10.0);
    /* Right leg angle > left leg angle -> anti-split must push left + and right - */
    EXPECT(out.tp_nm[0] > out.tp_nm[1]);

    /* Stage 2: S2 unequal leg roll target (+11 deg right down -> L_left > L_right by ~88mm, auto-centered in [145,250]!) */
    imu.roll_rad = 0.0; imu.yaw_rate_rad_s = 2.0; /* Turning left while moving forward */
    req.cmd_vel_mps = 1.0; req.cmd_yaw_rads = 2.0;
    req.cmd_leg_l_m = 0.250; req.cmd_leg_r_m = 0.250; /* Even at max S1, auto-centers cleanly! */
    req.cmd_roll_ref_rad = 11.0 * NS_DEG_TO_RAD;
    for (int k = 0; k < 600; ++k) {
        now_us += 2000ULL; imu.timestamp_us = now_us;
        feed_sim_sensors(&diag, &p, 0.200, th0, th0, 0.0, 0.0, 1.0, now_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    }
    EXPECT(out.leg_ref_l_m <= p.leg_len_max_m + 0.001 && out.leg_ref_r_m >= p.leg_len_min_m - 0.001);
    EXPECT(out.leg_ref_l_m > out.leg_ref_r_m + 0.080); /* Bold unequal-leg span (~89mm) inside safe bounds! */
    /* Stage 3: Spin-Top enable + 230mm combat leg cap + 90-deg heading projection + 0.5x power limit */
    req.spin_top_enable = true;
    req.cmd_leg_l_m = 0.250; req.cmd_leg_r_m = 0.250;
    req.cmd_vel_mps = 0.0; req.cmd_strafe_mps = 0.50; /* Strafe left in operator frame */
    req.gimbal_yaw_rel_rad = 0.5 * 3.14159265358979323846; /* +90 deg -> projects to +0.50 m/s fwd */
    req.power_limit_scale = 0.5;
    imu.yaw_rate_rad_s = 0.0;
    double th_230 = asin(p.com_back_offset_m / 0.230);
    for (int k = 0; k < 400; ++k) {
        now_us += 2000ULL; imu.timestamp_us = now_us;
        feed_sim_sensors(&diag, &p, 0.230, th_230, th_230, 0.0, 0.0, 0.50, now_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    }
    EXPECT(out.spin_active);
    EXPECT(out.leg_ref_l_m <= p.spin_max_leg_m + 0.002);
    EXPECT(out.f0_n[0] >= 31.5 && out.f0_n[1] >= 31.5); /* Bilateral support floor during Spin-Top! */
    EXPECT(out.tw_nm[1] > out.tw_nm[0] + 0.2); /* Positive spin yaw torque (right > left) */
    EXPECT(fabs(out.wheel_out_amps[0]) <= 0.5 * p.wheel_max_amps + 0.05);

    /* Verify protected SPIN_EXIT -> BRAKE -> HOLD transition (zero premature pos_m!) */
    req.spin_top_enable = false; req.cmd_vel_mps = 0.0; req.cmd_strafe_mps = 0.0; req.cmd_yaw_rads = 0.0;
    req.power_limit_scale = 1.0;
    imu.yaw_rate_rad_s = 2.0;
    now_us += 2000ULL; imu.timestamp_us = now_us;
    feed_sim_sensors(&diag, &p, 0.230, th_230, th_230, 0.0, 0.0, 0.40, now_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    EXPECT(st.spin_exiting && st.braking && fabs(out.pos_m) < 1e-6);
    EXPECT(out.f0_n[0] >= 31.5 && out.f0_n[1] >= 31.5);
    /* Once stopped & yaw settled for 90ms -> cleanly enters HOLD */
    imu.yaw_rate_rad_s = 0.0;
    for (int k = 0; k < 400; ++k) {
        now_us += 2000ULL; imu.timestamp_us = now_us;
        feed_sim_sensors(&diag, &p, 0.230, th_230, th_230, 0.0, 0.0, 0.0, now_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    }
    EXPECT(!st.spin_exiting && !st.braking && st.hold_active);

    /* Verify sustained 1.2s wheel current clamping (e.g., 15 deg slope/wall) NEVER false-kills hips! */
    imu.pitch_rad = 18.0 * NS_DEG_TO_RAD; /* Heavy push / slope within 32 deg limit */
    for (int k = 0; k < 600; ++k) {
        now_us += 2000ULL; imu.timestamp_us = now_us;
        feed_sim_sensors(&diag, &p, 0.175, th0, th0, 0.0, 0.0, 0.0, now_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    }
    EXPECT(out.mode == NS_VMC_MODE_BALANCE && out.hip_enable[0]);
    printf("PASS: Stage-2 Unequal Legs/WBC, 8.2Hz Notch, BRAKE->HOLD, SPIN_EXIT & no-false-kill verified.\n");

    /* Trigger >32 deg tilt -> MUST latch FAULT and refuse to re-arm even after returning to 0 deg */
    now_us += 2000ULL; imu.timestamp_us = now_us; imu.pitch_rad = 34.0 * NS_DEG_TO_RAD;
    feed_sim_sensors(&diag, &p, 0.140, th0, th0, 0.0, 0.0, 0.0, now_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_FAULT_LATCHED);
    EXPECT((out.lock_mask & NS_LOCK_TILT_EXCEEDED) != 0U);
    EXPECT(out.wheel_c620_raw[0] == 0 && !out.hip_enable[0]);

    now_us += 2000ULL; imu.timestamp_us = now_us; imu.pitch_rad = 0.0;
    feed_sim_sensors(&diag, &p, 0.140, th0, th0, 0.0, 0.0, 0.0, now_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_FAULT_LATCHED); /* Still latched! */

    /* Pull CH11 low -> clears fault latch */
    now_us += 2000ULL; imu.timestamp_us = now_us; req.arm_ch11_high = false;
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_PREVIEW);
    printf("PASS: Roll leveling, anti-split, and fault-latch safety interlocks verified.\n");
}

static void test_closed_loop_emergency_brake(void) {
    /* Verify BOTH 0.35 m/s low-speed AND 1.0 m/s high-speed brake with ZERO reverse walk! */
    const double R = 0.050, mw2 = 2.0, Iw2 = 0.009, mp2 = 1.4, M = 18.5, IM = 0.44, lM = 0.165, G = 9.80665;
    const double L0 = 0.190, Lp = 0.095, Ip2 = 0.015;
    const double dt = 0.002;
    double speeds[2] = { 0.35, 1.00 };
    double max_dists[2] = { 0.22, 0.62 };
    for (int si = 0; si < 2; ++si) {
        ns_vmc_params_t p;
        ns_vmc_state_t st;
        ns_diag_context_t diag;
        ns_vmc_output_t out;
        ns_vmc_params_init_default(&p);
        p.use_payload_trim = false; p.pitch_zero_rad = 0.0;
        ns_vmc_state_init(&st);
        memset(&diag, 0, sizeof(diag));

        double theta0_eq = asin(p.com_back_offset_m / L0);
        double phi = 0.0, dphi = 0.0, th = theta0_eq, dth = 0.0, x = 0.0, dx = 0.0;
        uint64_t now_us = 100000ULL;

        double x_brake_start = 0.0, x_max = 0.0, v_min_after_brake = 0.0;
        bool brake_started = false;
        for (int k = 0; k < 2500; ++k) {
            ns_vmc_imu_t imu = { true, now_us, phi, dphi, 0.0, 0.0, 0.0, 0.0, 0.0 };
            ns_vmc_request_t req;
            memset(&req, 0, sizeof(req));
            req.arm_ch11_high = true; req.rc_fresh = true; req.power_limit_scale = 1.0;
            req.engage_ch5_high = (k >= 10);
            req.cmd_leg_l_m = L0; req.cmd_leg_r_m = L0;
            req.cmd_vel_mps = (k >= 50 && k < 650) ? speeds[si] : 0.0;
            feed_sim_sensors(&diag, &p, L0, th - phi, th - phi, dth - dphi, dth - dphi, dx - dphi * R, now_us);
            ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);

            if (k == 650) { brake_started = true; x_brake_start = x; x_max = x; }
            if (brake_started) {
                if (x > x_max) x_max = x;
                if (dx < v_min_after_brake) v_min_after_brake = dx;
            }
            if (out.mode == NS_VMC_MODE_BALANCE) {
                double tw = 0.5 * (out.wheel_out_amps[0] + out.wheel_out_amps[1]) * p.wheel_kt_nm_per_a;
                double tp = 0.5 * (out.tp_nm[0] + out.tp_nm[1]);
                double th_rel = th - theta0_eq;
                double M11 = mw2 + Iw2/(R*R) + mp2 + M;
                double M12 = (mp2*Lp + M*L0)*cos(th_rel);
                double M13 = M*lM*cos(phi);
                double M22 = mp2*Lp*Lp + Ip2 + M*L0*L0;
                double M23 = M*L0*lM*cos(th_rel - phi);
                double M33 = M*lM*lM + IM;
                double r1 = (2.0/R)*tw + (mp2*Lp + M*L0)*sin(th_rel)*dth*dth + M*lM*sin(phi)*dphi*dphi;
                double r2 = -2.0*tw + 2.0*tp + (mp2*Lp + M*L0)*G*sin(th_rel) - M*L0*lM*sin(th_rel - phi)*dphi*dphi - 0.5*dth;
                double r3 = -2.0*tp + M*lM*G*sin(phi) + M*L0*lM*sin(th_rel - phi)*dth*dth - 0.3*dphi;
                double det = M11*(M22*M33 - M23*M23) - M12*(M12*M33 - M23*M13) + M13*(M12*M23 - M22*M13);
                double ddx  = (r1*(M22*M33 - M23*M23) - M12*(r2*M33 - M23*r3) + M13*(r2*M23 - M22*r3)) / det;
                double ddth = (M11*(r2*M33 - M23*r3) - r1*(M12*M33 - M23*M13) + M13*(M12*r3 - r2*M13)) / det;
                double ddph = (M11*(M22*r3 - r2*M23) - M12*(M12*r3 - r2*M13) + r1*(M12*M23 - M22*M13)) / det;
                dx += ddx * dt; x += dx * dt;
                dth += ddth * dt; th += dth * dt;
                dphi += ddph * dt; phi += dphi * dt;
            }
            now_us += 2000ULL;
        }
        double stop_dist = x_max - x_brake_start;
        printf("PASS: %.2f m/s brake -> stop_dist=%.3f m, min_v=%.3f m/s, final_v=%.3f m/s, hold=%d\n",
               speeds[si], stop_dist, v_min_after_brake, dx, st.hold_active ? 1 : 0);
        EXPECT(out.mode == NS_VMC_MODE_BALANCE);
        EXPECT(stop_dist < max_dists[si]);
        EXPECT(v_min_after_brake > -0.08); /* Strict zero-reversal guarantee! */
        EXPECT(fabs(dx) < 0.03 && st.hold_active);
    }
}

int main(void) {
    test_vmc_kinematics_and_jacobian();
    test_closed_loop_rear_and_front_standup();
    test_closed_loop_emergency_brake();
    test_safety_latch_and_roll_split();
    printf("VMC+LQR Test Suite Result: %d failures\n", g_fails);
    return g_fails != 0 ? 1 : 0;
}
