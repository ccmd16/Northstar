#include "northstar/ns_hi91_imu.h"
#include "northstar/ns_bmi_pitch.h"
#include "northstar/ns_tf_log.h"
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
    printf("PASS: Unequal legs, BRAKE->HOLD, SPIN_EXIT and tilt guard verified.\n");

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

static void testLegRate(void)
{
    ns_vmc_params_t p;
    ns_vmc_state_t st;
    ns_vmc_request_t req = {0};
    ns_diag_context_t diag = {0};
    ns_vmc_imu_t imu = {0};
    ns_vmc_output_t out;
    ns_vmc_params_init_default(&p);
    ns_vmc_state_init(&st);
    st.mode = NS_VMC_MODE_BALANCE;
    st.ch5_low_seen = true;
    st.leg_ref_l_m = st.leg_ref_r_m = 0.250;
    req.cmd_leg_l_m = req.cmd_leg_r_m = 0.250;
    req.arm_ch11_high = req.engage_ch5_high = req.rc_fresh = true;
    imu.valid = true;
    imu.roll_rad = p.roll_zero_rad;
    double theta = asin(p.com_back_offset_m / 0.250);
    double peakError = 0.0, peakDifference = 0.0;
    /* 传感器一致性测试。车身转动，腿相对车身反向转动，地面坐标下腿应基本不动。 */
    for (unsigned i = 0; i < 1000U; ++i) {
        double w = 2.0 * 3.141592653589793 * 5.64;
        double phase = w * (double)i * 0.002;
        imu.timestamp_us = 5000000ULL + 2000ULL * i;
        imu.pitch_rad = 0.015 * sin(phase);
        imu.pitch_rate_rad_s = 0.015 * w * cos(phase);
        double rel = theta - imu.pitch_rad;
        double rate = -imu.pitch_rate_rad_s;
        feed_sim_sensors(&diag, &p, 0.250, rel, rel, rate, rate, 0.0, imu.timestamp_us);
        diag.channels[NS_CH_J3].last_damiao.torque_nm += 1.6 * p.hip_fb_sign[0];
        diag.channels[NS_CH_J3 + 2].last_damiao.torque_nm += 0.4 * p.hip_fb_sign[2];
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
        EXPECT(out.mode == NS_VMC_MODE_BALANCE && out.lock_mask == 0U);
        EXPECT(fabs(out.tpFeedback - 1.0) < 1e-8);
        EXPECT(fabs(out.legGyro - st.dphi_filt) < 1e-8);
        if (i >= 250U) {
            peakError = fmax(peakError, fabs(st.dtheta_filt));
            peakDifference = fmax(peakDifference, fabs(out.legGyro - out.pitchFb));
        }
    }
    EXPECT(peakError < 0.035 && peakDifference > 0.20);
    printf("Leg rate cancellation, peak residual %.4f rad/s\n", peakError);
}

static void testParking(void)
{
    ns_vmc_params_t p;
    ns_vmc_state_t st;
    ns_vmc_request_t req = {0};
    ns_diag_context_t diag = {0};
    ns_vmc_imu_t imu = {0};
    ns_vmc_output_t out;
    ns_vmc_params_init_default(&p);
    ns_vmc_state_init(&st);
    st.mode = NS_VMC_MODE_BALANCE;
    st.ch5_low_seen = true;
    st.hold_active = false;
    st.braking = true;
    st.brake_quiet_s = 0.079;
    st.pos_m = 0.051;
    req.arm_ch11_high = req.engage_ch5_high = req.rc_fresh = true;
    req.cmd_leg_l_m = req.cmd_leg_r_m = 0.145;
    imu.valid = true;
    imu.roll_rad = p.roll_zero_rad;
    imu.timestamp_us = 5000000ULL;
    double theta = asin(p.com_back_offset_m / 0.145);
    feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0.0, 0.0, 0.0, imu.timestamp_us);
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    EXPECT(st.hold_active && !st.braking && st.pos_m == 0.0);
    EXPECT(out.posFeedbackM > 0.048 && out.posFeedbackM < 0.051);
    double previous = out.posFeedbackM;
    for (unsigned i = 0; i < 85U; ++i) {
        imu.timestamp_us += 2000ULL;
        feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0, 0, 0, imu.timestamp_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
        EXPECT(out.posFeedbackM <= previous && previous - out.posFeedbackM < 0.001);
        previous = out.posFeedbackM;
    }
    EXPECT(fabs(out.posFeedbackM) < 1e-9 && st.hold_blend == 1.0);
    st.pos_m = 0.080;
    /* 复现 70.919 秒附近的短转向。保持前后参考，转向仍立即响应。 */
    for (unsigned i = 0; i < 2000U; ++i) {
        req.cmd_yaw_rads = i < 5U ? 0.152 : 0.0;
        imu.timestamp_us += 2000ULL;
        feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0, 0, 0, imu.timestamp_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
        EXPECT(st.hold_active && !st.braking);
        if (i < 5U) EXPECT(fabs(out.wheel_out_amps[1] - out.wheel_out_amps[0]) > 0.01);
    }
    EXPECT(st.pos_m > 0.065 && st.pos_m < 0.066);
    EXPECT(fabs(out.posFeedbackM - 2.6 * st.pos_m) < 1e-6);
    ns_vmc_state_t held = st;
    /* 模拟打滑后位置误差较大，正反方向的修正量均应受限。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        st = held;
        st.pos_m = sign * 0.299;
        st.holdSlowMps = sign * 0.7;
        st.still_time_s = 3.1;
        req.cmd_leg_l_m = req.cmd_leg_r_m = 0.250;
        imu.timestamp_us += 2000ULL;
        feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0, 0, sign * 0.01, imu.timestamp_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
        EXPECT(fabs(out.posFeedbackM - sign * 0.30) < 1e-6);
        EXPECT(fabs(out.holdSpeedMps - sign * 0.045) < 1e-6);
        EXPECT(st.com_offset_trim_m == held.com_offset_trim_m && st.still_time_s == 0.0);
        imu.timestamp_us += 2000ULL;
        feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0, 0, sign * 0.9, imu.timestamp_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
        EXPECT(out.holdSpeedMps == 0.0);
    }
    st = held;
    req.cmd_leg_l_m = req.cmd_leg_r_m = 0.145;
    req.cmd_yaw_rads = -0.152;
    for (unsigned i = 0; i < 22U; ++i) {
        imu.timestamp_us += 2000ULL;
        feed_sim_sensors(&diag, &p, 0.145, theta, theta, 0, 0, 0, imu.timestamp_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    }
    EXPECT(!st.hold_active && st.drive_was_active);
    st = held;
    req.cmd_yaw_rads = 0.40;
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    EXPECT(!st.hold_active && st.drive_was_active);
    st = held;
    req.cmd_yaw_rads = 0.0;
    req.cmd_vel_mps = -0.10;
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    EXPECT(!st.hold_active && st.drive_was_active && out.holdSpeedMps == 0.0);
    st = held;
    req.cmd_vel_mps = 0.0;
    req.rc_fresh = false;
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_PREVIEW && (out.lock_mask & NS_LOCK_USER_DISARMED));
    EXPECT(!st.ch5_low_seen && st.pos_m == 0.0 && st.holdSlowMps == 0.0);
    EXPECT(out.wheel_out_amps[0] == 0.0 && out.wheel_out_amps[1] == 0.0);
    st = held;
    req.rc_fresh = true;
    diag.channels[NS_CH_J3].last_rx_ts_us -= 65000ULL;
    ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, imu.timestamp_us, &out);
    EXPECT(out.mode == NS_VMC_MODE_FAULT_LATCHED && (out.lock_mask & NS_LOCK_HIP_STALE));
    EXPECT(!out.hip_enable[0] && out.wheel_c620_raw[0] == 0 && out.wheel_c620_raw[1] == 0);
}

static unsigned csvColumns(const char *text)
{
    unsigned n = 1;
    for (; *text; ++text) n += *text == ',';
    return n;
}

static void testTfInputs(void)
{
    uint8_t regs[9] = {0,0,0x05,0x04,0x03,0x29,4,0x02,0x24};
    ns_tf_time_t t;
    EXPECT(TfDecodeTime(regs, &t));
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_OK && t.valid);
    EXPECT(TfFatTime(&t) == ((44UL<<25)|(2U<<21)|(29U<<16)|(3U<<11)|(4U<<5)|2U));
    EXPECT(TfCheckClock(NULL, &t) == TF_RTC_IO && !t.valid && t.year == 0);
    regs[8] = 0x27;
    EXPECT(!TfDecodeTime(regs, &t) && !t.valid);
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_CALENDAR && !t.valid);
    EXPECT(TfFatTime(&t) == 0x210000U);
    regs[5] = 1;
    regs[2] = 0x85;
    EXPECT(!TfDecodeTime(regs, &t));
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_LOW && !t.valid);
    regs[0] = 0x20;
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_STOP && !t.valid);
    regs[0] = 0;
    regs[2] = 0x1A;
    EXPECT(!TfDecodeTime(regs, &t));
    regs[2] = 0x59;
    regs[0] = 0x20;
    EXPECT(!TfDecodeTime(regs, &t));
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_STOP && !t.valid);
    regs[0] = 0;
    EXPECT(TfCheckClock(regs, &t) == TF_RTC_OK && t.valid && t.second == 59);
    regs[7] = 0x81;
    EXPECT(!TfDecodeTime(regs, &t));

    ns_tf_power_t p = {0};
    TfPowerSample(&p, 65535);
    TfPowerSample(&p, 0);
    TfPowerSample(&p, 32768);
    EXPECT(p.mv == 18150 && p.min_mv == 0 && p.max_mv == 36300 && p.count == 3);
    ns_tf_wheel_t w = {0};
    TfWheelSample(&w, 6000);
    TfWheelSample(&w, -8192);
    TfWheelSample(&w, 1024);
    EXPECT(w.frames == 3 && TfCurrentMa(w.peak) == -10000);
    EXPECT(TfCurrentMa(16384) == 20000 && TfCurrentMa(-16384) == -20000);

    ns_tf_stop_t stop = {0};
    ns_tf_rc_t r = {.seen=1, .link_seen=1, .ch_ms=100, .link_ms=90};
    EXPECT(!TfUpdateStop(&stop, 0, 0, 1, &r, 249));
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 251));
    EXPECT(stop.reason == TF_STOP_CH_TIMEOUT && stop.ms == 251 && stop.from == 3 && stop.to == 0);
    EXPECT(!TfUpdateStop(&stop, 0, 0, 1, &r, 1500) && stop.ms == 251 && stop.count == 1);
    r.ch_ms = 1500;
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 1500) && stop.reason == TF_STOP_LQ_ZERO);
    r.link[2] = 90;
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 1500) && stop.reason == TF_STOP_LINK_TIMEOUT);
    r.ch_ms = UINT32_MAX - 100U;
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 51) && stop.reason == TF_STOP_CH_TIMEOUT);
    r.ok = 1;
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 1600) && stop.reason == TF_STOP_CH11);
    r.arm = 1;
    EXPECT(TfUpdateStop(&stop, 3, 1, 0, &r, 1602) && stop.reason == TF_STOP_CH5);
    r.engage = 1;
    EXPECT(TfUpdateStop(&stop, 2, 1, 0, &r, 1604) && stop.reason == TF_STOP_STAND_TIMEOUT);
    EXPECT(!TfUpdateStop(&stop, 2, 3, 0, &r, 1606));
    EXPECT(TfUpdateStop(&stop, 3, 4, 260, &r, 1608) && stop.reason == TF_STOP_FAULT);
    EXPECT(!TfUpdateStop(&stop, 4, 0, 1, &r, 1610) && stop.lock == 260);
    r.estop = 1;
    EXPECT(TfUpdateStop(&stop, 3, 0, 1, &r, 1700) && stop.reason == TF_STOP_PA15);
    r.estop = 2;
    EXPECT(TfUpdateStop(&stop, 1, 0, 1, &r, 1702) && stop.reason == TF_STOP_UART);
    printf("PASS: RTC calendar, ADC, signed current peaks and latched stop events.\n");
}

static void test_tf_log_ring_and_csv(void) {
    ns_tf_ring_t ring;
    ns_tf_sample_t s, out;
    char hdr[NS_TF_CSV_CAP];
    char row[NS_TF_CSV_CAP];
    char tiny[16];
    uint32_t i;

    ns_tf_ring_init(&ring);
    EXPECT(ns_tf_ring_used(&ring) == 0UL);
    EXPECT(!ns_tf_ring_pop(&ring, &out));

    for (i = 0UL; i < NS_TF_RING_CAP + 5UL; ++i) {
        memset(&s, 0, sizeof(s));
        s.t_ms = 1000UL + i * 10UL;
        s.mode = 3U;
        s.bmi_valid = 1U;
        s.bmi_rpy_mdeg[0] = -1234;
        s.bmi_rpy_mdeg[1] = 5205;
        s.bmi_gyro_mdps[1] = -42050;
        s.bmi_acc_mg[2] = 1000;
        s.hi_fresh = 1U;
        s.hi_frames = i + 1UL;
        s.hi_rpy_mdeg[1] = 10300;
        s.phi_err_d10 = -5;
        s.l_l_mm = 140;
        s.l_r_mm = 140;
        s.v_mms = -125;
        bool ok = ns_tf_ring_push(&ring, &s);
        if (i < NS_TF_RING_CAP - 1U) {
            EXPECT(ok);
        } else {
            EXPECT(!ok);
        }
    }
    EXPECT(ns_tf_ring_used(&ring) == NS_TF_RING_CAP - 1U);
    EXPECT(ring.pushed == NS_TF_RING_CAP - 1U);
    EXPECT(ring.dropped == 6UL);

    EXPECT(ns_tf_ring_pop(&ring, &out));
    EXPECT(out.t_ms == 1000UL);
    EXPECT(ns_tf_format_csv_header(hdr, sizeof(hdr)) > 100U);
    EXPECT(strncmp(hdr, "t_ms,mode,bmi_valid,", 20) == 0);
    EXPECT(csvColumns(hdr) == 148U);
    EXPECT(sizeof(ns_tf_sample_t) <= 312U);
    EXPECT(strstr(hdr, ",tf_drop,rtc_status,rtc_boot,pos_fb_mm,hold_dv_mms,rot_l,rot_r,"
                       "hip_age_ms,pitch_fb_mrads,leg_rel_mrads,leg_rate_mrads,"
                       "tp_cmd_mnm,tp_fb_mnm,leg_gyro_mrads,ctrl_gap_ms,can_events,pitch_corr_urad\r\n") != NULL);
    EXPECT(ns_tf_format_csv_row(&out, row, sizeof(row)) > 60U);
    EXPECT(strstr(row, "-1.234,5.205,0.000") != NULL);
    EXPECT(strstr(row, "-42.050") != NULL);
    EXPECT(strstr(row, "-0.5,140,140,-125,0,0,0,") != NULL);
    EXPECT(TfPeek(&ring, 0)->t_ms == 1010 && TfPeek(&ring, 1)->t_ms == 1020);
    EXPECT(TfPeek(&ring, ns_tf_ring_used(&ring)) == NULL);
    TfConsume(&ring, 2);
    EXPECT(TfPeek(&ring, 0)->t_ms == 1030);
    out.rtc = (ns_tf_time_t){27,1,1,0,4,5,1};
    out.rc.ch_ms = 996;
    out.rc.seen = 1;
    out.rc.link_seen = 1;
    out.rc.link[0] = 78;
    out.rc.link[1] = 80;
    out.rc.link[2] = 96;
    out.rc.link[3] = (uint8_t)-7;
    out.rc.link[9] = (uint8_t)-3;
    out.wheel[0].raw = -8192;
    out.wheel[1].raw = 4096;
    out.rtcStatus = TF_RTC_OK;
    out.rtcBoot = TF_RTC_LOW;
    out.posFeedbackMm = -61;
    out.holdDvMms = 24;
    out.rotor[0] = 8191;
    out.rotor[1] = 1024;
    out.hipAgeMs = UINT16_MAX;
    out.pitchFb = -517;
    out.legRelative = 91;
    out.legRate = -413;
    out.tpCmd = 4201;
    out.tpFeedback = -3870;
    out.legGyro = -506;
    out.ctrlGapMs = 3;
    out.canEvents = 5;
    out.pitchCorrUrad = -153;
    for (i = 0; i < 16U; ++i) out.rc.ch[i] = (uint16_t)(990 + i);
    EXPECT(ns_tf_format_csv_row(&out, row, sizeof(row)) > 0);
    EXPECT(strstr(row, ",1,20270101,000405,0,0,1,1,996,4,") != NULL);
    EXPECT(strstr(row, ",-78,-80,96,-7,0,0,0,0,0,-3,990,991,992,") != NULL);
    EXPECT(strstr(row, ",1004,1005,") != NULL && strstr(row, ",-10000,5000,") != NULL);
    EXPECT(strstr(row, ",0,3,-61,24,8191,1024,65535,-517,91,-413,4201,-3870,-506,3,5,-153\r\n") != NULL);
    EXPECT(csvColumns(row) == csvColumns(hdr));
    EXPECT(strcmp(row + strlen(row) - 2, "\r\n") == 0);
    printf("TF CSV: %u columns, %zu header bytes, %zu sample bytes in RAM\n",
           csvColumns(hdr), strlen(hdr), sizeof(s));
    memset(&out, 0x88, sizeof(out));
    EXPECT(ns_tf_format_csv_row(&out, row, sizeof(row)) > 0 && csvColumns(row) == csvColumns(hdr));
    EXPECT(ns_tf_format_csv_header(tiny, sizeof(tiny)) == 0U);
    EXPECT(ns_tf_format_csv_row(&out, tiny, sizeof(tiny)) == 0U);
    printf("PASS: Dual-IMU TF ring buffer and fixed-point CSV formatter verified.\n");
}

static void test_hi91_imu_mapping_and_freshness(void) {
    ns_hi91_t h;
    ns_hi91_imu_state_t st;
    ns_vmc_imu_t out;

    memset(&h, 0, sizeof(h));
    ns_hi91_imu_init(&st);
    h.frames = 10UL;
    h.progressing = true;
    h.rx_ms = 1000UL;
    h.status = 0x00E8U; /* HI14R frame counter can hit all BAD_ATTITUDE bits! */
    h.rpy_deg[0] = 2.0f;    /* +2 deg roll */
    h.rpy_deg[1] = -5.0f;   /* -5 deg HI pitch -> +5 deg chassis nose-down */
    h.rpy_deg[2] = 179.0f;
    h.gyro_dps[0] = -10.0f; /* -hi_x -> +10 deg/s chassis pitch rate */
    h.gyro_dps[1] = 4.0f;   /* +hi_y -> +4 deg/s chassis roll rate */
    h.gyro_dps[2] = 20.0f;  /* +hi_z -> +20 deg/s yaw rate */
    h.accel_g[1] = 0.10f;   /* +hi_y -> +0.10 g fwd */

    EXPECT(!ns_hi91_fresh(&h, 1005UL));       /* Legacy bitmask rejects counter 0x00E8 */
    EXPECT(ns_hi91_fresh_hi14r(&h, 1005UL));  /* HI14R stream freshness accepts it */
    EXPECT(ns_hi91_fresh_hi14r(&h, 999UL));   /* SysTick race rx_ms=1000 > now_ms=999 still fresh! */
    EXPECT(ns_hi91_to_vmc_imu(&st, &h, 1005UL, 1005000ULL, &out));
    EXPECT(out.valid);
    EXPECT(fabs(out.roll_rad  * NS_RAD_TO_DEG - 2.0) < 1e-4);
    EXPECT(fabs(out.pitch_rad * NS_RAD_TO_DEG - 5.0) < 1e-4);
    EXPECT(fabs(out.yaw_rad   * NS_RAD_TO_DEG - 179.0) < 1e-4);
    EXPECT(out.pitch_rate_rad_s > 0.10);

    /* Wrap across +180 -> -179 deg: continuous yaw must advance to +181 deg! */
    h.rpy_deg[2] = -179.0f;
    h.rx_ms = 1010UL;
    EXPECT(ns_hi91_to_vmc_imu(&st, &h, 1015UL, 1015000ULL, &out));
    EXPECT(fabs(out.yaw_rad * NS_RAD_TO_DEG - 181.0) < 1e-4);

    /* Stale (>50ms) must mark valid = false */
    EXPECT(!ns_hi91_to_vmc_imu(&st, &h, 1070UL, 1070000ULL, &out));
    EXPECT(!out.valid);
    printf("PASS: HI14R [2,-1,3] mapping, counter-status freshness, and yaw unwrap verified.\n");
}

static void test_dual_imu_fusion_and_crc_survival(void) {
    ns_hi91_t h;
    ns_dual_imu_state_t dual;
    ns_vmc_imu_t bmi, hi, fused;
    uint32_t k;

    /* 1. Single CRC glitch must NOT drop HI14R progressing flag */
    memset(&h, 0, sizeof(h));
    h.progressing = true;
    h.frames = 42UL;
    h.rx_ms = 500UL;
    ns_hi91_feed(&h, 0x5AU, 505UL);
    ns_hi91_feed(&h, 0xA5U, 505UL);
    ns_hi91_feed(&h, 0x4CU, 505UL);
    ns_hi91_feed(&h, 0x00U, 505UL);
    for (k = 4U; k < 82U; ++k) ns_hi91_feed(&h, 0xAAU, 505UL);
    EXPECT(h.crc_errors >= 1UL);
    EXPECT(h.progressing);
    EXPECT(ns_hi91_fresh_hi14r(&h, 510UL));

    /* 2. Dual-IMU fusion: BMI088 rate/yaw + slow HI14R pitch/roll offset anchor + dropout survival */
    ns_dual_imu_init(&dual);
    memset(&bmi, 0, sizeof(bmi));
    memset(&hi, 0, sizeof(hi));
    bmi.valid = true; bmi.pitch_rad = -3.0 * NS_DEG_TO_RAD; bmi.roll_rad = 1.0 * NS_DEG_TO_RAD;
    bmi.pitch_rate_rad_s = 0.05; bmi.yaw_rad = 3.10;
    hi.valid = true; hi.pitch_rad = 0.0; hi.roll_rad = 0.0; hi.pitch_rate_rad_s = -0.40;
    hi.yaw_rad = 0.50;

    for (k = 0U; k < 40U; ++k) {
        EXPECT(ns_dual_imu_fuse(&dual, &bmi, &hi, 1000ULL + k * 2000ULL, 0.002, &fused));
    }
    EXPECT(fused.valid);
    EXPECT(fabs(fused.pitch_rad * NS_RAD_TO_DEG - 0.0) < 0.05);
    EXPECT(fabs(fused.roll_rad  * NS_RAD_TO_DEG - 0.0) < 0.05);
    /* Fast channel MUST use BMI088 rate (+0.05), never lagged HI14R rate (-0.40)! */
    EXPECT(fabs(fused.pitch_rate_rad_s - 0.05) < 1e-6);

    /* 3. HI14R drops out mid-run -> fused stream stays healthy on BMI088 + latched offset */
    hi.valid = false;
    bmi.pitch_rad = -1.5 * NS_DEG_TO_RAD;
    bmi.yaw_rad = -3.10; /* Wrapped across +pi */
    EXPECT(ns_dual_imu_fuse(&dual, &bmi, &hi, 90000ULL, 0.002, &fused));
    EXPECT(fused.valid);
    EXPECT(fabs(fused.pitch_rad * NS_RAD_TO_DEG - 1.5) < 0.05);
    /* Continuous yaw initialized near hi (0.50 rad) + tiny positive unwrap across +pi */
    EXPECT(fused.yaw_rad > 0.50 && fused.yaw_rad < 0.70);

    /* 4. BMI invalid fallback to HI14R */
    bmi.valid = false;
    hi.valid = true; hi.pitch_rad = 2.0 * NS_DEG_TO_RAD;
    EXPECT(ns_dual_imu_fuse(&dual, &bmi, &hi, 92000ULL, 0.002, &fused));
    EXPECT(fused.valid);
    EXPECT(fabs(fused.pitch_rad * NS_RAD_TO_DEG - 2.0) < 1e-6);
    printf("PASS: Dual-IMU fusion, yaw continuity, HI14R dropout continuity, and single-CRC survival verified.\n");
}

static void test_closed_loop_leg_swing_drive(void) {
    /* Verify 18kg leg-swing-back drive: legs sweep back (> +10 deg), chassis stays flat (< 2.0 deg phi)! */
    const double R = 0.050, mw2 = 1.8, Iw2 = 0.009, mp2 = 1.4, M = 18.0, IM = 0.34, lM = 0.148, G = 9.80665;
    const double L0 = 0.200, Lp = 0.100, Ip2 = 0.0147;
    const double dt = 0.002;
    ns_vmc_params_t p;
    ns_vmc_state_t st;
    ns_diag_context_t diag;
    ns_vmc_output_t out;

    ns_vmc_params_init_default(&p);
    p.pitch_zero_rad = 0.0;
    p.roll_zero_rad = 0.0;
    ns_vmc_state_init(&st);
    memset(&diag, 0, sizeof(diag));

    double theta0_eq = asin(p.com_back_offset_m / L0);
    double phi = 0.0, dphi = 0.0, th = theta0_eq, dth = 0.0, x = 0.0, dx = 0.0;
    uint64_t now_us = 100000ULL;
    double peak_th_fwd_deg = 0.0, peak_phi_fwd_deg = 0.0, v_fwd_end = 0.0, v_rev_end = 0.0;

    for (int k = 0; k < 2800; ++k) {
        ns_vmc_imu_t imu = { true, now_us, phi, dphi, 0.0, 0.0, 0.0, 0.0, 0.0 };
        ns_vmc_request_t req;
        memset(&req, 0, sizeof(req));
        req.arm_ch11_high = true; req.rc_fresh = true; req.power_limit_scale = 1.0;
        req.engage_ch5_high = (k >= 10);
        req.cmd_leg_l_m = L0; req.cmd_leg_r_m = L0;
        if (k >= 50 && k < 1050) req.cmd_vel_mps = 1.40;
        else if (k >= 1750 && k < 2450) req.cmd_vel_mps = -1.00;
        feed_sim_sensors(&diag, &p, L0, th - phi, th - phi, dth - dphi, dth - dphi, dx - dphi * R, now_us);
        ns_vmc_lqr_step(&st, &p, &diag, &imu, &req, now_us, &out);

        if (k >= 50 && k < 1050) {
            double th_rel_deg = (th - theta0_eq) * NS_RAD_TO_DEG;
            double phi_deg = phi * NS_RAD_TO_DEG;
            if (th_rel_deg > peak_th_fwd_deg) peak_th_fwd_deg = th_rel_deg;
            if (fabs(phi_deg) > peak_phi_fwd_deg) peak_phi_fwd_deg = fabs(phi_deg);
        }
        if (k == 1049) v_fwd_end = dx;
        if (k == 2449) v_rev_end = dx;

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
    printf("PASS: Leg-swing drive -> peak_th_fwd=+%.2f deg, |peak_phi_fwd|=%.2f deg, v_fwd=%.2f m/s, v_rev=%.2f m/s\n",
           peak_th_fwd_deg, peak_phi_fwd_deg, v_fwd_end, v_rev_end);
    EXPECT(out.mode == NS_VMC_MODE_BALANCE);
    EXPECT(peak_th_fwd_deg > 10.0);  /* Must sweep legs back noticeably! */
    EXPECT(peak_phi_fwd_deg < 2.0);  /* Chassis must stay level! */
    EXPECT(v_fwd_end > 1.25 && v_rev_end < -0.85 && x > 0.30);
}

static void testGravityCorrection(void)
{
    /* 模长接近 1g 时，0.4 m/s² 的水平加速度仍能伪装成约 2.3 度倾斜。 */
    for (int sign = -1; sign <= 1; sign += 2) {
        double error = sign * 0.040;
        double bias = 0.0;
        EXPECT(fabs(BmiPitchCorrection(true, true, error, 0.002, &bias) - 0.30 * error) < 1e-9);
        EXPECT(bias == 0.0);
        EXPECT(fabs(BmiPitchCorrection(true, false, error, 0.002, &bias) - 0.30 * error) < 1e-9);
        EXPECT(bias == 0.0);
        EXPECT(fabs(BmiPitchCorrection(false, false, error, 0.002, &bias) - 0.50 * error) < 1e-9);
        EXPECT(bias == 0.0);
        EXPECT(fabs(BmiPitchCorrection(false, true, error, 0.002, &bias) - 1.50 * error) < 1e-9);
        EXPECT(fabs(bias - 0.02 * error * 0.002) < 1e-12);
        bias = sign * 0.01499999;
        (void)BmiPitchCorrection(true, true, sign * 0.005, 0.002, &bias);
        EXPECT(bias == sign * 0.015);
    }
    printf("PASS: Pitch correction during braking and stationary calibration verified.\n");
}

int main(void) {
    test_vmc_kinematics_and_jacobian();
    test_closed_loop_rear_and_front_standup();
    test_closed_loop_emergency_brake();
    test_closed_loop_leg_swing_drive();
    test_safety_latch_and_roll_split();
    testLegRate();
    testGravityCorrection();
    testParking();
    test_tf_log_ring_and_csv();
    testTfInputs();
    test_hi91_imu_mapping_and_freshness();
    test_dual_imu_fusion_and_crc_survival();
    printf("VMC+LQR Test Suite Result: %d failures\n", g_fails);
    return g_fails != 0 ? 1 : 0;
}
