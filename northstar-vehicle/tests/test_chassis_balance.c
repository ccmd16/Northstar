/* Runs the same controller as the MC02. These are synthetic frames, never hardware I/O. */
#include "northstar/ns_balance.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_protocol.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x)                                                                                           \
    do {                                                                                                   \
        if (!(x)) {                                                                                        \
            fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x);                                           \
            exit(1);                                                                                       \
        }                                                                                                  \
    } while (0)
#define HOLD NS_RUN_MODE_HIP_HOLD
#define BAL NS_RUN_MODE_BALANCE
#define OFF NS_RUN_MODE_PREVIEW
static ns_balance_state_t s;
static ns_balance_params_t p;
static ns_diag_context_t d;
static ns_balance_request_t r;
static ns_balance_output_t o;
static ns_imu_sample_t imu;
static uint64_t now;
static const double dt = 0.002;

static void set_q(unsigned i, double deg) {
    d.channels[2 + i].last_damiao.position_rad =
        p.hip_zero_320_rad[i] + p.hip_fb_sign[i] * deg * NS_DEG_TO_RAD;
}

static void reset(void) {
    memset(&d, 0, sizeof d);
    memset(&r, 0, sizeof r);
    memset(&o, 0, sizeof o);
    memset(&imu, 0, sizeof imu);
    ns_balance_state_init(&s);
    ns_balance_params_init_default(&p);
    imu.valid = true;
    imu.pitch_rad = p.pitch_zero_trim_rad;
    now = 1000000;
    for (unsigned j = 0; j < 6; ++j)
        d.channels[j].seen_valid_state = true;
    for (unsigned i = 0; i < 4; ++i) {
        set_q(i, p.hip_stand_target_sw_deg[i]);
        d.channels[i + 2].last_damiao.state_code = NS_DM_STATE_ENABLED;
    }
}

static void tick(ns_run_mode_t mode) {
    now += 2000;
    imu.timestamp_us = now;
    for (unsigned i = 0; i < 6; ++i)
        d.channels[i].last_rx_ts_us = now;
    r.requested_mode = mode;
    ns_balance_step(&s, &p, NULL, &d, &imu, &r, now, &o);
    if (o.active_mode == OFF || o.active_mode == HOLD) {
        CHECK(!o.wheel_c620_raw_cmd[0] && !o.wheel_c620_raw_cmd[1]);
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (o.active_mode == OFF)
            CHECK(!o.hip_should_enable[i]);
        if (o.hip_should_enable[i] && !o.hip_send_enable[i]) {
            /* Decode the quantized MIT frame, including the nonzero velocity LSB. */
            ns_can_frame_t f;
            ns_can_encode_dm_mit((uint16_t)(3 + i), o.hip_preview_raw_pos_rad[i], 0.0, o.hip_cmd_kp[i],
                                 o.hip_cmd_kd[i], o.hip_cmd_tff_nm[i], 12.5, 45, 54, &f);
            const uint8_t *b = f.data;
            double q = ns_damiao_uint_to_double((b[0] << 8) | b[1], -12.5, 12.5, 16);
            double v = ns_damiao_uint_to_double((b[2] << 4) | (b[3] >> 4), -45, 45, 12);
            double kp = ns_damiao_uint_to_double(((b[3] & 15) << 8) | b[4], 0, 500, 12);
            double kd = ns_damiao_uint_to_double((b[5] << 4) | (b[6] >> 4), 0, 5, 12);
            double ff = ns_damiao_uint_to_double(((b[6] & 15) << 8) | b[7], -54, 54, 12);
            const ns_damiao_feedback_t *fb = &d.channels[2 + i].last_damiao;
            CHECK(fabs(ff + kp * (q - fb->position_rad) + kd * (v - fb->velocity_rad_s)) <=
                  p.hip_max_torque_nm);
        }
    }
}

static void ready(void) {
    reset();
    for (int k = 0; k < 670; ++k)
        tick(HOLD);
    CHECK(o.active_mode == HOLD && o.wait_mask == 0U && o.enabled_mask == 15U);
}
static void balance(void) {
    ready();
    tick(BAL);
    CHECK(o.active_mode == BAL);
}

static void remote_tests(void) {
    ns_balance_rc_t rc = {0};
    ns_balance_request_t cmd;
    rc.valid = true;
    rc.last_ch_ms = 2000;
    rc.ch[10] = rc.ch[4] = rc.ch[6] = 1811;
    rc.ch[0] = rc.ch[1] = 992;
#define CMD(t, stop, expected)                                                                             \
    do {                                                                                                   \
        ns_balance_remote(&rc, t, stop, &cmd);                                                             \
        CHECK(cmd.requested_mode == expected);                                                             \
    } while (0)
    CMD(2000, false, OFF);
    rc.ch[10] = 172;
    CMD(2001, false, OFF);
    CHECK(cmd.reset_fault);
    rc.ch[10] = 1811;
    CMD(2002, false, HOLD);
    rc.ch[4] = 172;
    CMD(2003, false, HOLD);
    rc.ch[4] = 1811;
    CMD(2004, false, BAL);
    CHECK(cmd.cmd_leg_u == 0 && cmd.cmd_vel_mps == 0 && cmd.cmd_yaw_rads == 0);
    CMD(2005, true, OFF);
    CMD(2006, false, OFF);
    rc.ch[10] = 172;
    CMD(2007, true, OFF);
    CHECK(!cmd.reset_fault);
    rc.ch[10] = 1811;
    CMD(2008, false, OFF);
    rc.ch[10] = 172;
    CMD(2009, false, OFF);
    rc.ch[10] = 1811;
    rc.ch[4] = 172;
    CMD(2010, false, HOLD);
    rc.ch[4] = 1811;
    rc.ch[1] = 1811;
    rc.ch[0] = 172;
    rc.ch[6] = 172;
    CMD(2011, false, BAL);
    CHECK(cmd.cmd_leg_u == 1 && cmd.cmd_vel_mps == 1.50 && cmd.cmd_yaw_rads == 2.4);
    CMD(2121, false, OFF);
    CHECK(!rc.arm_low_seen);
    rc.last_ch_ms = 2122;
    CMD(2122, false, OFF);
    rc.ch[10] = 172;
    CMD(2123, false, OFF);
    rc.ch[10] = 1811;
    rc.lq_seen = true;
    rc.last_lq_ms = 2124;
    rc.lq = 0;
    CMD(2124, false, OFF);
    CHECK(!rc.arm_low_seen);
    rc.lq = 80;
    rc.last_ch_ms = 3210;
    rc.ch[10] = 172;
    CMD(3210, false, OFF);
    CHECK(!rc.arm_low_seen && !cmd.reset_fault);
#undef CMD
}

static void interlock_tests(void) {
    reset();
    for (int k = 0; k < 410; ++k) {
        tick(NS_RUN_MODE_AXIS_VERIFY);
        CHECK((o.wheel_out_amps[0] != 0.0) == (k < 200));
    }
    reset();
    for (unsigned i = 0; i < 4; ++i)
        d.channels[i + 2].last_damiao.state_code = 0;
    unsigned pulses = 0;
    for (int k = 0; k < 70; ++k) {
        tick(k == 0 ? HOLD : BAL);
        CHECK(o.active_mode != BAL);
        pulses += o.hip_send_enable[0];
    }
    CHECK(pulses == 12 && (o.lock_reason_mask & NS_LOCK_HIP_ENABLE));
    tick(OFF);
    CHECK(s.fault_latched);
    r.reset_fault = true;
    tick(OFF);
    CHECK(!s.fault_latched);
    reset();
    set_q(0, -87.49);
    set_q(1, -51.22);
    set_q(2, -86.95);
    set_q(3, -51.23);
    double peak = 0.0;
    for (int k = 0; k < 700; ++k) {
        double last = o.hip_target_sw_deg[1];
        tick(k < 50 ? HOLD : BAL);
        CHECK(o.active_mode == HOLD && (k < 50 || (o.wait_mask & NS_WAIT_CH5)));
        if (k > 1)
            peak = fmax(peak, fabs(last - o.hip_target_sw_deg[1]));
        if (k)
            for (unsigned i = 0; i < 4; ++i)
                set_q(i, o.hip_target_sw_deg[i]);
    }
    CHECK(peak < 0.05);
    tick(HOLD);
    tick(BAL);
    CHECK(o.active_mode == BAL);
    printf("early_pickup_max_deg=%.7f\n", peak);
    ready();
    imu.pitch_rad += 16 * NS_DEG_TO_RAD;
    tick(BAL);
    CHECK(o.active_mode == HOLD && (o.wait_mask & NS_WAIT_POSE));
    imu.pitch_rad = p.pitch_zero_trim_rad;
    tick(BAL);
    CHECK(o.active_mode == HOLD);
    tick(HOLD);
    r.cmd_vel_mps = 0.1;
    tick(BAL);
    CHECK(o.wait_mask & NS_WAIT_STICKS);
    r.cmd_vel_mps = 0;
    tick(BAL);
    CHECK(o.active_mode == HOLD);
    tick(HOLD);
    tick(BAL);
    CHECK(o.active_mode == BAL);
    for (int k = 0; k < 240; ++k)
        tick(BAL);
    double last = o.hip_cmd_tff_nm[0];
    tick(HOLD);
    CHECK(fabs(o.hip_cmd_tff_nm[0] - last) < 0.025 && o.active_mode == HOLD);
    balance();
    d.channels[4].last_damiao.state_code = 0;
    tick(BAL);
    CHECK(o.active_mode == OFF && (o.lock_reason_mask & NS_LOCK_HIP_ENABLE));
    d.channels[4].last_damiao.state_code = 1;
    tick(BAL);
    CHECK(o.active_mode == OFF);
    balance();
    imu.valid = false;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_IMU_STALE);
    balance();
    imu.roll_rad = 23 * NS_DEG_TO_RAD;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_TILT_EXCEEDED);
    balance();
    d.channels[0].seen_valid_state = false;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_WHEEL_STALE);
    balance();
    d.channels[5].seen_valid_state = false;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_HIP_STALE);
    balance();
    d.channels[2].last_damiao.mos_temp_c = 86;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_OVERTEMP);
    balance();
    d.channels[2].last_damiao.state_code = NS_DM_ERR_OVERCURRENT;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_MOTOR_FAULT);
    balance();
    now += 40000;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_CONTROL_GAP);
    balance();
    ns_balance_force_stop(&s, &o, NS_LOCK_CAN_TX);
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_CAN_TX);
    balance();
    imu.pitch_rad = NAN;
    tick(BAL);
    CHECK(o.active_mode == OFF);
    balance();
    d.channels[1].last_c620.rotor_rpm = 7100;
    tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_OVERSPEED);
    balance();
    d.channels[4].last_damiao.torque_nm = -14.5;
    for (int k = 0; k < 22; k++)
        tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_HIP_OVERLOAD);
    balance();
    set_q(2, -86.0);
    for (int k = 0; k < 94; k++)
        tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_HIP_TRACK);
    balance();
    p.hip_max_torque_nm = 9.0;
    for (int k = 0; k < 2000; k++) {
        for (unsigned i = 0; i < 4; ++i) {
            set_q(i, p.hip_stand_target_sw_deg[i] + 9.5 * sin(k * 0.07 + i));
            d.channels[2 + i].last_damiao.velocity_rad_s = 44 * cos(k * 0.11 - i);
        }
        tick(BAL);
        CHECK(o.active_mode == BAL && o.torque_limited_mask);
    }
    balance();
    imu.pitch_rad += 0.15;
    imu.pitch_rate_rad_s = 0.3;
    for (int k = 0; k < 670; ++k)
        tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_SATURATION);
    puts("interlocks=pass");
}

static void sense(double v, double yaw, double rate) {
    for (unsigned i = 0; i < 2; i++) {
        double linear = v + (i ? 0.5 : -0.5) * yaw * p.track_m - rate * p.wheel_radius_m;
        double rpm = linear * p.wheel_gear_ratio / p.wheel_radius_m * p.wheel_fb_sign[i] * 30.0 / NS_PI;
        d.channels[i].last_c620.rotor_rpm = (int16_t)round(rpm);
        d.channels[i].last_c620.rotor_omega_rad_s = round(rpm) * NS_PI / 30.0;
    }
    imu.yaw_rate_rad_s = yaw;
    imu.pitch_rate_rad_s = rate;
}

static void motion_tests(void) {
    balance();
    r.cmd_vel_mps = 0.70;
    for (int k = 0; k < 700; k++)
        tick(BAL);
    CHECK(o.lock_reason_mask & NS_LOCK_SATURATION); /* speed command, no wheel response */
    balance();
    CHECK(fabs(o.hip_cmd_kp[0] - 120) < 1e-6);
    double old_u = 0, peak = 0, peak_ff = 0, last = 0, t99 = 0;
    double prev_v = 0, prev_y = 0;
    for (int k = 0; k < 9000; k++) {
        sense(prev_v, prev_y, 0);
        r.cmd_leg_u = k < 4200 ? 1 : 0;
        r.cmd_vel_mps = k < 1500 ? 0.7 : k < 2000 ? -0.35 : 0;
        r.cmd_yaw_rads = k < 400 ? 1 : k < 1200 ? -1 : 0;
        tick(BAL);
        CHECK(o.active_mode == BAL && o.leg_u >= 0 && o.leg_u <= 1);
        CHECK(fabs(o.leg_u - old_u) <= dt * p.leg_rate_per_s + 1e-9);
        CHECK(fabs(s.vel_ref_mps - prev_v) <= dt * 1.35 + 1e-9 &&
              fabs(s.yaw_ref_rads - prev_y) <= dt * 4.8 + 1e-9);
        if (fabs(s.leg_rate) > 0.002 || fabs(s.vel_ref_mps) > 0.001)
            CHECK(s.still_time_s == 0.0);
        if (k == 900)
            CHECK(fabs(o.hip_cmd_kp[0] - 90) < 1e-6);
        if (!t99 && o.leg_u >= 0.999)
            t99 = (k + 1) * dt;
        if (k > 0)
            peak_ff = fmax(peak_ff, fabs(last - o.hip_cmd_tff_nm[1]));
        last = o.hip_cmd_tff_nm[1];
        for (unsigned i = 0; i < 4; i++) {
            peak = fmax(peak, fabs(o.hip_target_sw_deg[i] - o.hip_meas_sw_deg[i]));
            set_q(i, o.hip_target_sw_deg[i]);
        }
        old_u = o.leg_u;
        prev_v = s.vel_ref_mps;
        prev_y = s.yaw_ref_rads;
    }
    CHECK(t99 > 7.1 && t99 < 7.6 && o.leg_u < 0.001 && peak < 0.020 && peak_ff < 0.026);
    CHECK(fabs(o.hip_cmd_kp[0] - 120) < 0.01 && fabs(s.online_trim_rad) < 1e-4);
    printf("leg_t999_s=%.3f\nleg_max_step_deg=%.6f\nff_max_step_nm=%.6f\n", t99, peak, peak_ff);
}

/* Sensitivity test, not a full vehicle model. Nonlinear cart + rigid pendulum,
 * wheel/IMU feedback and first-order current lag. Ideal hip following, no gas
 * spring load, slip or gearbox stiction. Integrate only the commanded C620 frames. */
static void plant(double m, double lag, double offset, double l0, int direction, int fast) {
    balance();
    double v = 0, th = direction * (fast ? 3.0 : 2.0) * NS_DEG_TO_RAD, w = 0, yaw = 0, x = 0, peak = 0,
           peak_a = 0;
    double amps[2] = {0}, stand_error = 0, speed_error = 0, yaw_error = 0, drift = 0, z = 0, min_u = 1;
    double high = 0, max_post = 0, stop_v = 0;
    const double mw = 0.9, rad = p.wheel_radius_m, ip = 0.31, g = 9.81;
    bool long_stand = (m == 13.95 && lag == 0.006 && direction == 1 && !fast);
    double late_drift = 0, late_zero = 0;
    for (int k = 0; k < (long_stand ? 58000 : 14000); k++) {
        double t = k * dt;
        r.cmd_vel_mps = direction * (t < 4    ? 0
                                     : t < 7  ? (fast ? 1.20 : 0.45)
                                     : t < 13 ? 0
                                     : t < 15 ? (fast ? -0.60 : -0.30)
                                              : 0);
        r.cmd_yaw_rads = direction * (t >= 5 && t < 6.4       ? (fast ? 1.50 : 0.55)
                                      : t >= 13.4 && t < 14.6 ? -0.45
                                                              : 0);
        r.cmd_leg_u = t >= 5.0 && t < 16.0 ? 1.0 : 0.0;
        if (k == 5500)
            w += direction * 0.09;
        if (k == 9300)
            w -= direction * 0.09;
        imu.pitch_rad = th + p.pitch_zero_trim_rad + offset;
        sense(v, yaw, w);
        tick(BAL);
        if (o.active_mode != BAL) {
            fprintf(stderr, "plant t=%.3f th=%.3f v=%.3f yaw=%.3f trip=%u m=%.2f lag=%.4f offset=%.4f\n", t,
                    th * NS_RAD_TO_DEG, v, yaw, (unsigned)o.lock_reason_mask, m, lag, offset);
            exit(1);
        }
        for (unsigned i = 0; i < 4; i++)
            set_q(i, o.hip_target_sw_deg[i]);
        for (unsigned i = 0; i < 2; i++) {
            double a = o.wheel_c620_raw_cmd[i] * 20.0 / 16384.0 * p.wheel_cmd_sign[i];
            amps[i] += dt / (lag + dt) * (a - amps[i]);
            peak_a = fmax(peak_a, fabs(a));
        }
        double l = l0 + 0.11 * o.leg_u, sn = sin(th), cs = cos(th);
        double tau = (amps[0] + amps[1]) * p.wheel_kt_nm_per_a;
        double m11 = m + mw, m12 = m * l * cs, m22 = ip + m * l * l, det = m11 * m22 - m12 * m12;
        double f1 = tau / rad + m * l * sn * w * w, f2 = m * g * l * sn - tau;
        v += dt * (m22 * f1 - m12 * f2) / det;
        w += dt * (-m12 * f1 + m11 * f2) / det;
        yaw += dt * ((amps[1] - amps[0]) * p.wheel_kt_nm_per_a * p.track_m / (2 * rad) - 0.08 * yaw) / 0.48;
        x += dt * v;
        th += dt * w;
        peak = fmax(peak, fabs(th) * NS_RAD_TO_DEG);
        if (t >= 2.5 && t < 4)
            stand_error = fmax(stand_error, fabs(th) * NS_RAD_TO_DEG);
        if (t >= 5.8 && t < 6.3) {
            speed_error = fmax(speed_error, fabs(v - r.cmd_vel_mps));
            yaw_error = fmax(yaw_error, fabs(yaw - r.cmd_yaw_rads));
        }
        if (t >= 9.7 && t < 10.99)
            stop_v = fmax(stop_v, fabs(v));
        high = fmax(high, o.leg_u);
        if (t >= 24)
            min_u = fmin(min_u, o.leg_u);
        if (k == 12500)
            z = x;
        if (k == 43000)
            late_zero = x;
        if (t >= 86)
            late_drift = fmax(late_drift, fabs(x - late_zero));
        if (t >= 25 && t < 28) {
            drift = fmax(drift, fabs(x - z));
            max_post = fmax(max_post, fabs(th) * NS_RAD_TO_DEG);
        }
    }
    if (long_stand) {
        printf("last30s_peak_displacement_m=%.6f\n", late_drift);
        CHECK(late_drift < 0.025);
    }
    printf("plant %d %.2f %.3f %.4f %.2f %d %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.5f %.5f\n", fast, m,
           lag, offset, l0, direction, peak, stand_error, speed_error, yaw_error, stop_v, max_post, drift,
           peak_a, high, min_u);
    CHECK(high > .999 && min_u < .001);
    CHECK(peak < 12 && stand_error < 1 && max_post < 1 && peak_a < 6.501);
    CHECK(speed_error < 0.15 && yaw_error < 0.15 && stop_v < 0.10 && drift < 0.06);
}

/* A separate actuator sensitivity check with finite inertia, viscous drag and opposing
 * torques that deliberately differ from the controller's feedforward. These are test
 * disturbances, not measured gas-spring forces or a model of the five-bar linkage. */
static void loaded_leg_test(void) {
    reset();
    double worst = 0, high = 0, peak_tau = 0;
    for (int k = 0; k < 10000; k++) {
        r.cmd_leg_u = k >= 1300 && k < 5500 ? 1.0 : 0.0;
        tick(k < 840 ? HOLD : BAL);
        CHECK(o.active_mode == (k < 840 ? HOLD : BAL));
        if (!s.hips_ready)
            continue;
        high = fmax(high, o.leg_u);
        for (unsigned j = 0; j < 4; j++) {
            ns_damiao_feedback_t *fb = &d.channels[2 + j].last_damiao;
            double dq = o.hip_preview_raw_pos_rad[j] - fb->position_rad;
            double t = o.hip_cmd_kp[j] * dq - o.hip_cmd_kd[j] * fb->velocity_rad_s + o.hip_cmd_tff_nm[j];
            double opposing = (j % 2 ? -7.1 : 6.5) * (1 - 0.65 * o.leg_u) * (1 + (j < 2 ? 0.1 : -0.1));
            double acc = (t - p.hip_cmd_sign[j] * opposing - 0.20 * fb->velocity_rad_s) / 0.045;
            fb->torque_nm = t;
            fb->velocity_rad_s += dt * acc;
            fb->position_rad += dt * fb->velocity_rad_s;
            worst = fmax(worst, fabs(dq) * NS_RAD_TO_DEG);
            peak_tau = fmax(peak_tau, fabs(t));
        }
    }
    CHECK(high > 0.999 && o.leg_u < 0.001 && worst < 5.0 && peak_tau <= 14);
    printf("synthetic_hip_max_error_deg=%.5f\nsynthetic_hip_peak_nm=%.5f\n", worst, peak_tau);
}

int main(void) {
    remote_tests();
    interlock_tests();
    motion_tests();
    loaded_leg_test();
    for (int fast = 0; fast <= 1; ++fast)
        for (int sign = -1; sign <= 1; sign += 2) {
            plant(13.95, fast ? 0.010 : 0.002, 0, 0.22, sign, fast);
            plant(13.95, 0.006, 0.006 * sign, 0.22, sign, fast);
            plant(13.1, 0.004, -0.006 * sign, 0.20, sign, fast);
            plant(14.8, 0.004, 0.006 * sign, 0.24, sign, fast);
        }
    return 0;
}
