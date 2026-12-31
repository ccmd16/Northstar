#include "northstar/ns_balance.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* The read-only field logger resolves these locations from the MC02 build. */
_Static_assert(sizeof(ns_balance_params_t) == 240, "Recheck live control block addresses");
_Static_assert(offsetof(ns_balance_params_t, pitch_zero_trim_rad) == 176, "Check trim readback offset");

static int failures;
#define CHECK(test) do { if (!(test)) { fprintf(stderr, "line %d: %s\n", __LINE__, #test); ++failures; } } while (0)

static ns_balance_params_t p;
static ns_balance_state_t state;
static ns_diag_context_t diag;
static ns_balance_output_t out;
static uint64_t now;
static uint16_t switch_override;
static bool drop_hip;

static void reset(double u) {
    memset(&diag, 0, sizeof(diag));
    ns_balance_params_init_default(&p);
    ns_balance_state_init(&state);
    state.leg_u_filt = u;
    now = 100000U;
}

static void motion_tick(ns_run_mode_t mode, double u, double pitch_from_original_deg,
                        double rate, double speed_cmd, double yaw_cmd) {
    ns_balance_request_t req = {.requested_mode = mode, .cmd_leg_u = u,
        .ch5_raw = switch_override ? switch_override : (mode == NS_RUN_MODE_BALANCE ? 1792 : 191),
        .cmd_vel_mps = speed_cmd, .cmd_yaw_rads = yaw_cmd};
    ns_imu_sample_t imu = {.valid = true, .timestamp_us = now,
                           .pitch_rate_rad_s = rate,
                           .pitch_rad = -0.005 + pitch_from_original_deg * NS_DEG_TO_RAD};
    for (int i = 0; i < 6; ++i) {
        diag.channels[i].seen_valid_state = true;
        diag.channels[i].last_rx_ts_us = now;
        if (i >= NS_CH_J3) diag.channels[i].last_damiao.state_code = (i==NS_CH_J3 && drop_hip) ? 0 : 1;
    }
    ns_balance_step(&state, &p, NULL, &diag, &imu, &req, now, &out);
    now += 2000U;
}

static void tick(ns_run_mode_t mode, double u, double pitch_from_original_deg) {
    motion_tick(mode, u, pitch_from_original_deg, 0.0, 0.0, 0.0);
}

static void set_speed(double v) {
    for (int i = 0; i < 2; ++i) {
        diag.channels[i].last_c620.rotor_omega_rad_s =
            p.wheel_fb_sign[i] * v * p.wheel_gear_ratio / p.wheel_radius_m;
    }
}

static void test_reversal(void) {
    const double u = 1.0 / 1639.0;
    /* Dec 30 incident. Recreate logged states, then mirror them. */
    const double samples[][4] = {
        {12.4, 2.0, -0.227, 0.000}, {13.5, 2.2, -0.999, -0.003},
        {13.7,-0.9, -1.147,-0.110}, {13.7,-1.4, -1.819, -0.350}
    };
    for (int sign = -1; sign <= 1; sign += 2) {
        reset(u);
        for (int n = 0; n < 600; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
        for (int n = 0; n < 4; ++n) {
            double rate = sign * samples[n][1] * NS_DEG_TO_RAD;
            double v = sign * samples[n][2];
            state.wheel_vel_filt_mps = v;
            state.wheel_pos_m = sign * samples[n][3];
            state.pitch_rate_filt_rads = rate;
            state.vel_ref_mps = n == 0 ? sign * 0.67 : 0.0;
            set_speed(v - rate * p.wheel_radius_m);
            motion_tick(NS_RUN_MODE_BALANCE, u, 2.7 + sign * samples[n][0],
                        rate, state.vel_ref_mps, 0.0);
            printf("replay p=%+.1f v=%+.3f => %+.2f/%+.2f A\n", out.pitch_deg, v,
                   out.wheel_out_amps[0], out.wheel_out_amps[1]);
            CHECK(out.active_mode == NS_RUN_MODE_BALANCE && out.lock_reason_mask == 0);
            CHECK(sign * out.wheel_out_amps[0] > 0.0 && sign * out.wheel_out_amps[1] > 0.0);
            CHECK(fabs(out.wheel_out_amps[0]) <= 6.5 && fabs(out.wheel_out_amps[1]) <= 6.5);
        }
        state.wheel_vel_filt_mps = 2.21 * sign;
        set_speed(2.21 * sign);
        tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(out.lock_reason_mask == (NS_LOCK_OVERSPEED | NS_LOCK_FAULT_LATCHED));
        CHECK(out.wheel_out_amps[0] == 0.0 && out.wheel_out_amps[1] == 0.0);
    }
}

static void test_stop_reference(void) {
    const double u = 1.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        for (int yaw = 0; yaw <= 1; ++yaw) {
            reset(u);
            for (int n = 0; n < 600; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
            motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, yaw ? 0 : dir * 0.2, yaw ? 0.7 : 0);
            /* Release at 0.685 m/s. The next 20 cm are coast-down,
             * not a position error that should pull the chassis back. */
            for (int n = 0; n < 450; ++n) {
                set_speed(dir * 0.685 * fmax(0.0, 1.0 - n / 300.0));
                tick(NS_RUN_MODE_BALANCE, u, 2.7);
            }
            printf("coast dir=%d yaw=%d x=%+.4f m\n",dir,yaw,out.wheel_pos_m);
            CHECK(fabs(out.wheel_pos_m) < 0.005);
            CHECK(fabs(out.wheel_out_amps[0]) < 0.02);
            set_speed(dir * 0.04);
            for (int n = 0; n < 400; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
            CHECK(dir * out.wheel_pos_m > 0.025);
        }
    }
}

static void test_recovery_boundaries(void) {
    const double u = 1.0 / 1639.0;
    reset(u);
    for (int n = 0; n < 600; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, 0, 0.5);
    set_speed(0.075);
    for (int n = 0; n < 435; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    CHECK(state.stop_left_ms > 0 && out.wheel_pos_m == 0.0);
    for (int n = 0; n < 150; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    CHECK(state.stop_left_ms == 0 && out.wheel_pos_m > 0.013);
    motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, 0, 0.5);
    set_speed(0.26);
    for (int n = 0; n < 550; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    CHECK(state.stop_left_ms > 0 && fabs(out.wheel_pos_m) < 1e-8);
    tick(NS_RUN_MODE_PREVIEW, u, 2.7);
    CHECK(state.stop_left_ms == 0 && state.stop_still_ms == 0);
    reset(u);
    for (int n = 0; n < 600; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    /* Verify unchanged small-angle feedback under opposing translation. */
    set_speed(-0.45);
    state.wheel_vel_filt_mps = -0.45;
    tick(NS_RUN_MODE_BALANCE, u, 6.7);
    const double expected = 10.5 * (1.0 + 0.18*u) * 4.0 * NS_DEG_TO_RAD -
                            2.4 * 0.45 + 0.85 * out.wheel_pos_m;
    CHECK(fabs(out.wheel_out_amps[0] * p.wheel_kt_nm_per_a - expected) < 1e-6);
    /* Even at large angles, rapid return must retain rate damping. */
    state.pitch_rate_filt_rads = -1.0;
    motion_tick(NS_RUN_MODE_BALANCE, u, 15.0, -1.0, 0, 0);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE && out.wheel_out_amps[0] < 0.0);
    tick(NS_RUN_MODE_PREVIEW, u, 2.7);
    CHECK(state.stop_left_ms == 0 && state.stop_still_ms == 0);
}

static void test_reference_slew(void) {
    const double u = 1.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        reset(u);
        tick(NS_RUN_MODE_BALANCE, u, 2.7);
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, dir, 0);
        CHECK(fabs(state.vel_ref_mps - dir * 0.0015) < 1e-8);
        state.vel_ref_mps = dir * 0.004;
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, -dir, 0);
        CHECK(fabs(state.vel_ref_mps - dir * 0.0013) < 1e-8);
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, -dir, 0);
        CHECK(state.vel_ref_mps == 0.0);
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, -dir, 0);
        CHECK(fabs(state.vel_ref_mps + dir * 0.0015) < 1e-8);
    }
}

static void check_rest(int ch7, double measured_offset_deg) {
    double u = (1811.0 - ch7) / 1639.0;
    reset(u);
    for (int n = 0; n < 500; ++n) tick(NS_RUN_MODE_BALANCE, u, measured_offset_deg);
    printf("CH7=%d residual=%+.3f deg  command=%+.3f/%+.3f A\n",
           ch7, out.pitch_deg, out.wheel_out_amps[0], out.wheel_out_amps[1]);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE && out.lock_reason_mask == 0);
    CHECK(fabs(out.pitch_deg) < 0.06);
    CHECK(fabs(out.wheel_out_amps[0]) < 0.05 && fabs(out.wheel_out_amps[1]) < 0.05);
}

static void hold_for(double u, double seconds, double left, double right) {
    diag.channels[NS_CH_W1].last_c620.rotor_omega_rad_s = -left * p.wheel_gear_ratio / p.wheel_radius_m;
    diag.channels[NS_CH_W2].last_c620.rotor_omega_rad_s = right * p.wheel_gear_ratio / p.wheel_radius_m;
    for (int i = 0; i < (int)(seconds * 500.0); ++i) {
        tick(NS_RUN_MODE_BALANCE, u, 3.95);
    }
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE);
}

static void check_trim_at_reversal(void) {
    const double u = 201.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        reset(u);
        hold_for(u, 0.1, 0, 0);
        /* Measured turnarounds: roughly 0.2 m from the hold reference,
         * often with one wheel still rolling and the other stopped. */
        state.wheel_pos_m = dir * 0.20;
        hold_for(u, 1.8, dir * 0.036, 0);
        hold_for(u, 1.2, 0, 0);
        printf("reversal at %+.3f m: learned trim = %+.5f deg\n",
               state.wheel_pos_m, state.online_trim_rad * NS_RAD_TO_DEG);
        CHECK(fabs(state.online_trim_rad) < 1e-10);
        CHECK(fabs(out.wheel_pos_m) > 0.20);
        CHECK(dir * out.wheel_out_amps[0] > 0.0);

        reset(u);
        hold_for(u, 0.1, 0, 0);
        state.wheel_pos_m = dir * 0.03;
        hold_for(u, 1.5, dir * 0.036, 0);
        CHECK(fabs(state.online_trim_rad) < 1e-10);
        hold_for(u, 0.6, 0, 0);
        CHECK(fabs(state.online_trim_rad) < 1e-10);
        hold_for(u, 0.7, 0, 0);
        CHECK(dir * state.online_trim_rad < 0.0);
        tick(NS_RUN_MODE_PREVIEW, u, 4.5);
        CHECK(state.online_trim_rad == 0.0 && state.still_time_s == 0.0);
        CHECK(out.wheel_c620_raw_cmd[0] == 0 && out.wheel_c620_raw_cmd[1] == 0);
    }
}

static void check_position_correction(void) {
    const double u = 201.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        reset(u);
        hold_for(u, 0.5, 0, 0);
        state.wheel_pos_m = dir * 0.20;
        hold_for(u, 0.1, 0, 0);
        /* Measured reversal distances, no velocity or pitch error. */
        for (int wheel = 0; wheel < 2; ++wheel) {
            const double tau = out.wheel_out_amps[wheel] * p.wheel_kt_nm_per_a;
            CHECK(fabs(tau - dir * 0.170) < 1e-6);
        }
        CHECK(p.lqr_k_vel_nm_per_mps == 2.40);
        state.wheel_pos_m = dir * 0.35;
        hold_for(u, 0.1, 0, 0);
        CHECK(fabs(out.wheel_out_amps[0]) < 1.29);
        tick(NS_RUN_MODE_PREVIEW, u, 4.5);
        CHECK(out.wheel_pos_m == 0.0);
        CHECK(out.wheel_c620_raw_cmd[0] == 0 && out.wheel_c620_raw_cmd[1] == 0);
    }
}

static void check_low_speed_split(void) {
    const double u = 201.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        reset(u);
        hold_for(u, 1.5, 0, 0);
        state.wheel_pos_m = dir * 0.16;
        hold_for(u, 0.2, dir * 0.04, 0);
        const double common = 2.4 * out.wheel_vel_mps + 0.85 * out.wheel_pos_m;
        const double left = out.wheel_out_amps[0] * p.wheel_kt_nm_per_a;
        const double right = out.wheel_out_amps[1] * p.wheel_kt_nm_per_a;
        const double shift = dir * (right - left) * 0.5 - 2.20 * 0.04;
        CHECK(shift > 0.001 && shift <= 0.03001);
        CHECK(fabs(left + right - 2 * common) < 1e-6);
        CHECK(left * dir > 0.0);
        hold_for(u, 0.1, 0.0, 0.0);
        CHECK(fabs(out.wheel_out_amps[0] - out.wheel_out_amps[1]) < 1e-6);
    }
}

static double common_extra_nm(void) {
    return 0.5 * (out.wheel_out_amps[0] + out.wheel_out_amps[1]) * p.wheel_kt_nm_per_a
           - 2.4 * (out.wheel_vel_mps - state.vel_ref_mps) - 0.85 * out.wheel_pos_m;
}

static void check_creep_assist(void) {
    const double u = 1.0 / 1639.0;
    for (int dir = -1; dir <= 1; dir += 2) {
        reset(u);
        for (int n = 0; n < 1500; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(fabs(common_extra_nm()) < 1e-8);
        const double speeds[] = {0.04, 0.08, 0.12, 0.16, 0.22};
        const double expected[] = {0.0464136, 0.05, 0.025, 0.0, 0.0};
        for (int i = 0; i < 5; ++i) {
            state.wheel_pos_m = dir * 0.16;
            state.wheel_vel_filt_mps = dir * speeds[i];
            set_speed(dir * speeds[i]);
            tick(NS_RUN_MODE_BALANCE, u, 2.7);
            printf("hold v=%+.3f extra=%+.5f Nm\n",out.wheel_vel_mps,common_extra_nm());
            CHECK(fabs(common_extra_nm() - dir * expected[i]) < 1e-6);
            CHECK(fabs(common_extra_nm() * 1000.0 - out.hold_assist_mnm) < 1.01);
            CHECK(fabs(out.wheel_out_amps[0] - out.wheel_out_amps[1]) < 1e-8);
        }
        state.wheel_vel_filt_mps = dir * 0.04;
        set_speed(dir * 0.04);
        tick(NS_RUN_MODE_BALANCE, u, 2.7 + dir * 4.8);
        CHECK(out.hold_assist_mnm == 0);
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, dir * 0.35, 0, 0);
        CHECK(out.hold_assist_mnm == 0);
        state.pitch_rate_filt_rads = 0.0;
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, 0, 0.4);
        CHECK(fabs(common_extra_nm()) < 1e-8);
        tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(state.stop_left_ms && fabs(common_extra_nm()) < 1e-8);
        for (int n = 0; n < 75; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(!state.stop_left_ms && dir * common_extra_nm() > 0.0 && fabs(common_extra_nm()) < 0.005);
        for (int n = 0; n < 200; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(dir * common_extra_nm() > 0.018);
        tick(NS_RUN_MODE_BALANCE, u, 2.7);
        CHECK(dir * out.hold_assist_mnm > 0);
        motion_tick(NS_RUN_MODE_BALANCE, u, 2.7, 0, dir * 0.4, 0);
        CHECK(fabs(common_extra_nm()) < 1e-8);
        tick(NS_RUN_MODE_PREVIEW, u, 2.7);
        CHECK(!out.wheel_c620_raw_cmd[0] && !out.wheel_c620_raw_cmd[1]);
        CHECK(!state.hold_ramp_ms && !out.hold_assist_mnm);
    }
    const double mid = 201.0 / 1639.0;
    reset(mid);
    hold_for(mid, 3.0, 0.0, 0.0);
    state.wheel_pos_m = 0.16;
    hold_for(mid, 0.2, 0.04, 0.04);
    CHECK(out.hold_assist_mnm > 0 && common_extra_nm() <= 0.050001);
    for (int i=0; i<500; ++i) {
        tick(NS_RUN_MODE_BALANCE, mid - (i/50 % 2) * 2.0/1639.0, 3.95);
        CHECK(out.hold_assist_mnm > 0 && state.leg_u_filt == mid);
    }
    tick(NS_RUN_MODE_BALANCE, 1.0, 3.95);
    CHECK(!out.hold_assist_mnm && !state.hold_ramp_ms);
    reset(1.0);
    for (int n = 0; n < 1500; ++n) tick(NS_RUN_MODE_BALANCE, 1.0, 4.2);
    set_speed(-0.08);
    state.wheel_vel_filt_mps = -0.08;
    state.wheel_pos_m = -0.14;
    tick(NS_RUN_MODE_BALANCE, 1.0, 4.2);
    CHECK(out.hold_assist_mnm == -50 && fabs(common_extra_nm() + 0.05) < 1e-6);
    motion_tick(NS_RUN_MODE_BALANCE, 1.0, 4.2, 0.0, 0, -0.7);
    CHECK(!out.hold_assist_mnm);
}

static void test_leg_reversal(void) {
    reset(0.0);
    tick(NS_RUN_MODE_BALANCE, 0.0, 2.7);
    double prev_step = 0.0, max_delta = 0.0, max_step = 0.0;
    for (int i = 0; i < 10800; ++i) {
        double goal = (i < 600 || (i >= 1200 && i < 6000)) ? 1.0 : 0.0;
        double prev = state.leg_u_filt;
        tick(NS_RUN_MODE_BALANCE, goal, 3.95);
        double step = state.leg_u_filt - prev;
        max_delta = fmax(max_delta, fabs(step - prev_step));
        max_step = fmax(max_step, fabs(step));
        prev_step = step;
        CHECK(out.active_mode == NS_RUN_MODE_BALANCE);
        if (i==5999) CHECK(fabs(1.0-state.leg_u_filt) < 0.001);
        if (fabs(goal - state.leg_u_filt) > 0.01) CHECK(out.hold_assist_mnm == 0);
    }
    printf("leg max delta u=%.8f step change=%.8f\n",max_step,max_delta);
    CHECK(state.leg_u_filt < 0.001 && max_step <= 0.00028001 && max_delta <= 0.000006);
}

static void set_hips(const double sw[4]) {
    for (int j=0; j<4; ++j) {
        diag.channels[NS_CH_J3+j].last_damiao.position_rad =
            p.hip_zero_320_rad[j] + p.hip_fb_sign[j] * sw[j] * NS_DEG_TO_RAD;
    }
}

static void test_rear_staging(void) {
    const double initial[] = {-132.6,-52.9,-131.6,-54.2};
    const double u = 1.0/1639.0;
    reset(u);
    set_hips(initial);
    tick(NS_RUN_MODE_PREVIEW, u, -9.7);
    for (int n=0; n<800; ++n) tick(NS_RUN_MODE_HIP_HOLD, u, -14.3);
    double staged[4];
    memcpy(staged, out.hip_target_sw_deg, sizeof(staged));
    for (int i=0; i<4; ++i) {
        const double offset = p.hip_stand_target_sw_deg[i] - staged[i];
        CHECK(offset >= 4.8 && offset <= 5.61 && staged[i] > initial[i]);
    }
    printf("rear pre-position %.3f %.3f %.3f %.3f deg\n",staged[0],staged[1],staged[2],staged[3]);
    set_hips(staged);
    for (int k=0; k<8; ++k) {
        for (int n=0;n<150;++n) tick(NS_RUN_MODE_HIP_HOLD, u, -14.2);
        tick(NS_RUN_MODE_BALANCE, u, -14.2);
        CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && !out.wheel_c620_raw_cmd[0]);
    }
    for (int n=0; n<250; ++n) tick(NS_RUN_MODE_BALANCE, u, -13.7);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && !out.wheel_c620_raw_cmd[1]);
    for (int n=0; n<200; ++n) tick(NS_RUN_MODE_HIP_HOLD, u, -13.7);
    tick(NS_RUN_MODE_BALANCE, u, -13.7);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE);
    for (int i=0;i<4;++i) CHECK(fabs(out.hip_target_sw_deg[i]-staged[i]) < 1e-6);
    double largest=0.0;
    for (int n=0;n<1800;++n) {
        const double before = out.hip_target_sw_deg[0];
        set_hips(out.hip_target_sw_deg);
        tick(NS_RUN_MODE_BALANCE, u, n<520 ? -8.0 : 2.7);
        largest = fmax(largest,fabs(out.hip_target_sw_deg[0]-before));
        if (n==200) CHECK(fabs(out.hip_target_sw_deg[0]-p.hip_stand_target_sw_deg[0]) < 0.02);
    }
    printf("rear maximum 2ms target change %.5f deg\n",largest);
    CHECK(largest <= 0.043 && !state.rear_low_start);
    CHECK(fabs(out.hip_target_sw_deg[0] - p.hip_stand_target_sw_deg[0]) < 0.06);
    tick(NS_RUN_MODE_PREVIEW, u, -14.3);
    CHECK(!state.rear_low_start && !out.hip_should_enable[0]);
}

static void rest_on_rear(void) {
    const double pose[] = {-106.2,-29.4,-105.2,-29.5};
    reset(0.0);
    set_hips(pose);
    tick(NS_RUN_MODE_BALANCE, 0.0, 2.7);
    /* 12:33:38.841: wheel request dropped while still rolling forward of vertical. */
    set_speed(-0.85);
    tick(NS_RUN_MODE_HIP_HOLD, 0.0, 1.6);
    set_speed(0.0);
    for (int i=0;i<1800;++i) tick(NS_RUN_MODE_HIP_HOLD,0.0,-14.1);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD);
    CHECK(fabs(out.hip_target_sw_deg[0]+104.95)<0.001);
}

static void test_hold_retry(void) {
    rest_on_rear();
    double last=out.hip_target_sw_deg[0], step=0.0;
    int wrong=0;
    /* A sustained high request must never turn the wheels on when the
     * angle enters the valid range during the new transition. */
    for(int i=0;i<1000;++i) {
        tick(NS_RUN_MODE_BALANCE,0.0,i<300 ? -14.1 : -13.4);
        if(out.wheel_c620_raw_cmd[0] || out.wheel_c620_raw_cmd[1] ||
           out.active_mode!=NS_RUN_MODE_HIP_HOLD) ++wrong;
        step=fmax(step,fabs(out.hip_target_sw_deg[0]-last));
        last=out.hip_target_sw_deg[0];
        set_hips(out.hip_target_sw_deg);
    }
    printf("hold retry final %.3f, step %.5f, premature wheel ticks %d\n",last,step,wrong);
    CHECK(wrong==0 && step<0.016 && fabs(last+110.45)<0.05);
    switch_override=1300;
    for(int i=0;i<200;++i) tick(NS_RUN_MODE_HIP_HOLD,0.0,-13.4);
    switch_override=0;
    tick(NS_RUN_MODE_BALANCE,0.0,-13.4);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD);
    for(int i=0;i<200;++i) tick(NS_RUN_MODE_HIP_HOLD,0.0,-13.4);
    CHECK(state.rear_ready_ms>=250U);
    tick(NS_RUN_MODE_BALANCE,0.0,-13.4);
    CHECK(out.active_mode==NS_RUN_MODE_BALANCE && fabs(out.hip_target_sw_deg[0]-last)<0.001);
    tick(NS_RUN_MODE_PREVIEW,0.0,-13.4);
    CHECK(!out.hip_should_enable[0] && !out.wheel_c620_raw_cmd[0]);
    rest_on_rear();
    /* Seven actual high/low durations in the failed stop, in 2 ms ticks. */
    const int dwell[][2]={{400,300},{350,350},{350,350},{550,350},{500,250},{500,450},{250,500}};
    wrong=0;
    for(int i=0;i<7;++i) {
        for(int a=0;a<2;++a) for(int k=0;k<dwell[i][a];++k) {
            tick(a?NS_RUN_MODE_HIP_HOLD:NS_RUN_MODE_BALANCE,0.0,-14.1);
            if(out.active_mode!=NS_RUN_MODE_HIP_HOLD || out.wheel_c620_raw_cmd[0] ||
               out.wheel_c620_raw_cmd[1]) ++wrong;
        }
    }
    CHECK(wrong==0 && state.rear_ready_ms==0U && fabs(out.hip_target_sw_deg[0]+110.45)<0.05);
    rest_on_rear();
    set_speed(0.4);
    tick(NS_RUN_MODE_BALANCE,0,-14.1);
    set_speed(0.0);
    for(int i=0;i<900;++i) tick(NS_RUN_MODE_BALANCE,0,-14.1);
    CHECK(out.active_mode==NS_RUN_MODE_HIP_HOLD && fabs(out.hip_target_sw_deg[0]+104.95)<0.01);
    rest_on_rear();
    for(int i=0;i<180;++i) tick(NS_RUN_MODE_BALANCE,0,-14.1);
    CHECK(out.hip_target_sw_deg[0] < -105.5);
    for(int i=0;i<800;++i) tick(NS_RUN_MODE_BALANCE,0,12.8);
    CHECK(out.active_mode==NS_RUN_MODE_HIP_HOLD && state.rear_ready_ms==0U);
    CHECK(fabs(out.hip_target_sw_deg[0]+104.95)<0.01);
    set_hips(p.hip_stand_target_sw_deg);
    for(int i=0;i<200;++i) tick(NS_RUN_MODE_HIP_HOLD,0,12.8);
    tick(NS_RUN_MODE_BALANCE,0,12.8);
    CHECK(out.active_mode==NS_RUN_MODE_BALANCE);
    rest_on_rear();
    for(int i=0;i<160;++i) tick(NS_RUN_MODE_BALANCE,0,-14.1);
    tick(NS_RUN_MODE_PREVIEW,0,-14.1);
    CHECK(!state.rear_retry && !state.watch_rear_rest && !state.retry_blend_ms &&
          !out.hip_should_enable[0] && !out.wheel_c620_raw_cmd[0]);
}

static void check_rear_launch(void) {
    const double u = 201.0 / 1639.0;
    reset(u);
    set_hips(p.hip_stand_target_sw_deg);
    tick(NS_RUN_MODE_PREVIEW, u, -9.8);
    for (int n = 0; n < 900; ++n) tick(NS_RUN_MODE_HIP_HOLD, u, -14.3);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD);
    CHECK(fabs(out.hip_target_sw_deg[0] + 104.95) < 0.01);
    CHECK(state.leg_u_filt < 0.001);
    tick(NS_RUN_MODE_BALANCE, u, -14.3);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && out.wheel_out_amps[1] == 0.0);
    /* A held-high switch must not launch as the body crosses the gate. */
    tick(NS_RUN_MODE_BALANCE, u, -11.0);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && out.wheel_out_amps[0] == 0.0);
    for (int n = 0; n < 200; ++n) tick(NS_RUN_MODE_HIP_HOLD, u, -11.0);
    tick(NS_RUN_MODE_BALANCE, u, -11.0);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE);
    CHECK(out.wheel_out_amps[0] < 0.0 && out.wheel_out_amps[0] >= -0.651);
    CHECK(out.wheel_out_amps[1] < 0.0 && out.wheel_out_amps[1] >= -0.651);
    for (int n = 0; n < 300; ++n) tick(NS_RUN_MODE_BALANCE, u, 2.7);
    CHECK(state.leg_u_filt < 0.001);
    for (int n = 0; n < 900; ++n) tick(NS_RUN_MODE_BALANCE, u, 3.95);
    CHECK(fabs(state.leg_u_filt - u) < 0.001);
    tick(NS_RUN_MODE_PREVIEW, u, 0);
    CHECK(out.wheel_c620_raw_cmd[0] == 0 && out.wheel_c620_raw_cmd[1] == 0);

    reset(u);
    for (int n = 0; n < 900; ++n) {
        tick(NS_RUN_MODE_HIP_HOLD, u, 13.9);
        set_hips(out.hip_target_sw_deg);
    }
    CHECK(fabs(state.leg_u_filt - u) < 0.001);
    tick(NS_RUN_MODE_BALANCE, u, 13.9);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE && out.wheel_out_amps[0] > 0.0);
}


static void test_launch_constraints(void) {
    /* Early high, failed hip tracking, then a deliberate front launch. */
    reset(0);
    set_hips(p.hip_stand_target_sw_deg);
    tick(NS_RUN_MODE_HIP_HOLD,0,13.2);
    for(int n=0;n<900;n++) tick(NS_RUN_MODE_BALANCE,0,13.2);
    CHECK(out.active_mode==NS_RUN_MODE_HIP_HOLD && !out.wheel_c620_raw_cmd[0]);
    diag.channels[NS_CH_J3].last_damiao.position_rad += 0.16;
    for(int n=0;n<150;n++) tick(NS_RUN_MODE_HIP_HOLD,0,13.2);
    tick(NS_RUN_MODE_BALANCE,0,13.2);
    CHECK(out.active_mode==NS_RUN_MODE_HIP_HOLD && !out.wheel_c620_raw_cmd[0]);
    set_hips(p.hip_stand_target_sw_deg);
    for(int n=0;n<150;n++) tick(NS_RUN_MODE_HIP_HOLD,0,13.2);
    tick(NS_RUN_MODE_BALANCE,0,13.2);
    CHECK(out.active_mode==NS_RUN_MODE_BALANCE && fabs(out.wheel_out_amps[0]-0.65)<1e-6);
    drop_hip=true;
    tick(NS_RUN_MODE_BALANCE,0,13.2);
    CHECK(state.fault_latched && (out.lock_reason_mask & NS_LOCK_HIP_DISABLED));
    CHECK(!out.wheel_c620_raw_cmd[0] && !out.wheel_c620_raw_cmd[1]);
    drop_hip=false;
    tick(NS_RUN_MODE_PREVIEW,0,13.2);
    CHECK(!out.hip_should_enable[0] && !out.wheel_c620_raw_cmd[1]);

    const double initial[4]={-132.6,-52.9,-131.6,-54.2};
    reset(0);
    set_hips(initial);
    for(int n=0;n<900;n++) {
        tick(NS_RUN_MODE_HIP_HOLD,0,-13.3);
        set_hips(out.hip_target_sw_deg);
    }
    tick(NS_RUN_MODE_BALANCE,0,-13.3);
    CHECK(out.active_mode==NS_RUN_MODE_BALANCE);
    for(int n=0;n<260;n++) {
        set_hips(out.hip_target_sw_deg);
        set_speed(-0.8*n/260.0);
        tick(NS_RUN_MODE_BALANCE,0,-12.2);
    }
    CHECK(state.fault_latched && out.active_mode==NS_RUN_MODE_PREVIEW);
    CHECK(!out.wheel_c620_raw_cmd[0] && !out.wheel_c620_raw_cmd[1] && !out.hip_should_enable[0]);
    tick(NS_RUN_MODE_BALANCE,0,2.7);
    CHECK(out.active_mode==NS_RUN_MODE_PREVIEW);
    tick(NS_RUN_MODE_PREVIEW,0,-12.2);
    CHECK(!state.fault_latched);
}


/* Sensor playback, not a plant model. Angles are the recorded low-height
 * error. Only the measured wheel rpm and IMU trace drive progress checks. */
typedef struct {
    int ms;
    double error_deg, rate_dps, rpm_l, rpm_r;
} start_sample_t;

static void replay_start(const char *name, const start_sample_t *samples, size_t count,
                         bool expect_stall) {
    const double rear[] = {-132.6,-52.9,-131.6,-54.2};
    reset(0);
    set_hips(samples[0].error_deg < 0 ? rear : p.hip_stand_target_sw_deg);
    const double tilt0 = samples[0].error_deg + 2.70;
    for (int n=0; n<900; ++n) {
        tick(NS_RUN_MODE_HIP_HOLD,0,tilt0);
        set_hips(out.hip_target_sw_deg);
    }
    size_t j=0;
    int stop_ms=-1;
    for (int ms=0; ms<=samples[count-1].ms; ms+=2) {
        while(j+1<count-1 && ms>samples[j+1].ms) ++j;
        const start_sample_t a=samples[j], b=samples[j+1];
        const double t=ms<=a.ms ? 0.0 : (double)(ms-a.ms)/(b.ms-a.ms);
        const double rpm[2]={a.rpm_l+t*(b.rpm_l-a.rpm_l), a.rpm_r+t*(b.rpm_r-a.rpm_r)};
        for (int k=0;k<2;k++) {
            diag.channels[k].last_c620.rotor_rpm=(int16_t)rpm[k];
            diag.channels[k].last_c620.rotor_omega_rad_s=rpm[k]*6.0*NS_DEG_TO_RAD;
        }
        motion_tick(NS_RUN_MODE_BALANCE,0,a.error_deg+t*(b.error_deg-a.error_deg)+2.70,
                    (a.rate_dps+t*(b.rate_dps-a.rate_dps))*NS_DEG_TO_RAD,0,0);
        if (out.active_mode!=NS_RUN_MODE_BALANCE) {
            CHECK(out.lock_reason_mask==(NS_LOCK_START_STALLED|NS_LOCK_FAULT_LATCHED));
            CHECK(!out.wheel_c620_raw_cmd[0] && !out.wheel_c620_raw_cmd[1]);
            stop_ms=ms;
            break;
        }
        for (int k=0;k<4;k++) {
            CHECK(out.hip_should_enable[k] && out.hip_cmd_kp[k]==90.0 && out.hip_cmd_kd[k]==4.2);
            if (ms==400) CHECK(fabs(out.hip_target_sw_deg[k]-p.hip_stand_target_sw_deg[k])<0.01);
        }
        set_hips(out.hip_target_sw_deg);
    }
    printf("replay %s stop_ms=%d expected_stall=%d\n",name,stop_ms,(int)expect_stall);
    CHECK(expect_stall ? (stop_ms>=380 && stop_ms<=540) : stop_ms==-1);
}

static void test_recorded_starts(void) {
    {
        static const start_sample_t samples[] = {
            {0, -16.6, -0.2, 0, 0}, /* Last HIP_HOLD observation */
            {72, -16.6, 0.6, 89.0, -9.0},
            {172, -16.4, -1.0, 458.0, -283.0},
            {272, -15.8, -1.7, 855.0, -542.0},
            {372, -15.0, 12.9, 1753.0, -1323.0},
            {472, -11.8, 47.9, 2795.0, -2378.0},
            {572, -5.4, 65.6, 3015.0, -2947.0},
            {672, 0.5, 41.1, 3071.0, -3033.0},
            {772, 5.0, 33.4, 2919.0, -2761.0},
            {872, 7.1, -19.6, 1808.0, -1767.0},
            {972, 6.3, 12.8, 1973.0, -1959.0},
            {1072, 6.6, -7.5, 1630.0, -1574.0},
            {1172, 6.0, 0.6, 1548.0, -1522.0}
        };
        replay_start("recovery-1", samples, sizeof(samples)/sizeof(samples[0]), false);
    }
    {
        static const start_sample_t samples[] = {
            {0, 10.5, -0.6, 0, 0}, /* Last HIP_HOLD observation */
            {78, 10.4, -0.3, -72.0, 16.0},
            {178, 10.1, 0.2, -377.0, 244.0},
            {278, 9.4, -11.1, -934.0, 791.0},
            {378, 6.1, -54.5, -1670.0, 1548.0},
            {478, 1.6, -41.2, -1696.0, 1653.0},
            {578, -1.8, -27.3, -1576.0, 1512.0},
            {678, -3.9, -13.8, -1317.0, 1247.0},
            {778, -4.3, -0.6, -1011.0, 968.0},
            {878, -4.1, 2.6, -888.0, 828.0},
            {978, -3.6, 2.2, -750.0, 721.0},
            {1078, -3.0, 6.0, -651.0, 548.0},
            {1178, -2.2, 6.5, -519.0, 491.0}
        };
        replay_start("stance-1", samples, sizeof(samples)/sizeof(samples[0]), false);
    }
    {
        static const start_sample_t samples[] = {
            {0, 10.7, -0.2, 0, 0}, /* Last HIP_HOLD observation */
            {74, 10.6, -0.3, -67.0, 2.0},
            {174, 10.3, 1.9, -258.0, 244.0},
            {274, 9.8, -8.9, -825.0, 774.0},
            {374, 6.7, -55.1, -1681.0, 1678.0},
            {474, 2.1, -46.2, -1656.0, 1628.0},
            {574, -1.5, -34.7, -1503.0, 1523.0},
            {674, -3.9, -19.7, -1331.0, 1215.0},
            {774, -4.4, 4.3, -925.0, 851.0},
            {874, -3.6, 7.2, -712.0, 665.0},
            {974, -2.9, 5.1, -616.0, 550.0},
            {1074, -2.2, 5.4, -484.0, 447.0},
            {1174, -1.9, 1.6, -486.0, 479.0}
        };
        replay_start("stance-2", samples, sizeof(samples)/sizeof(samples[0]), false);
    }
    {
        static const start_sample_t samples[] = {
            {0, 10.5, -0.1, 0, 0}, /* Last HIP_HOLD observation */
            {18, 10.5, -0.2, -19.0, 2.0},
            {118, 10.3, -0.1, -160.0, 10.0},
            {218, 10.0, -1.0, -566.0, 341.0},
            {318, 8.9, -21.1, -1342.0, 1063.0},
            {418, 4.6, -46.6, -1723.0, 1648.0},
            {518, 0.4, -36.2, -1664.0, 1646.0},
            {618, -2.7, -26.6, -1447.0, 1345.0},
            {718, -4.2, -10.3, -1227.0, 1146.0},
            {818, -4.5, 1.4, -940.0, 891.0},
            {918, -4.1, 3.4, -781.0, 774.0},
            {1018, -3.4, 6.6, -641.0, 608.0},
            {1118, -2.6, 6.0, -530.0, 472.0},
            {1218, -1.9, 5.5, -528.0, 462.0}
        };
        replay_start("creep-1", samples, sizeof(samples)/sizeof(samples[0]), false);
    }
    {
        static const start_sample_t samples[] = {
            {0, 10.5, 0.0, 0, 0}, /* Last HIP_HOLD observation */
            {14, 10.5, -0.1, -15.0, 2.0},
            {114, 10.4, -0.8, -90.0, 16.0},
            {214, 10.2, 0.9, -429.0, 408.0},
            {314, 9.0, -24.6, -1147.0, 1056.0},
            {414, 4.7, -40.3, -1587.0, 1540.0},
            {514, 0.5, -34.1, -1591.0, 1535.0},
            {614, -2.5, -23.2, -1444.0, 1341.0},
            {714, -4.0, -5.3, -1084.0, 1031.0},
            {814, -3.8, 5.0, -781.0, 801.0},
            {914, -3.1, 4.0, -727.0, 631.0},
            {1014, -2.6, 3.3, -603.0, 577.0},
            {1114, -1.9, 12.9, -555.0, 336.0},
            {1214, -0.4, 17.3, -515.0, 202.0}
        };
        replay_start("creep-2", samples, sizeof(samples)/sizeof(samples[0]), false);
    }
    {
        static const start_sample_t samples[] = {
            {0, -16.0, -0.1, 0, 0}, /* Last HIP_HOLD observation */
            {50, -16.0, -0.2, 27.0, 0.0},
            {150, -15.9, -0.6, 301.0, -114.0},
            {250, -15.7, -2.3, 818.0, -672.0},
            {350, -15.3, 1.3, 1479.0, -1143.0},
            {450, -14.8, 3.4, 2314.0, -1980.0},
            {550, -14.4, 0.8, 3124.0, -2648.0},
            {650, -14.4, -1.9, 3957.0, -3434.0},
            {750, -15.2, -30.6, 4794.0, -4652.0}
        };
        replay_start("reentry-2", samples, sizeof(samples)/sizeof(samples[0]), true);
    }
    {
        static const start_sample_t samples[] = {
            {0, -16.1, -0.4, 0, 0}, /* Last HIP_HOLD observation */
            {36, -16.1, -0.1, 0.0, -7.0},
            {136, -16.0, -0.9, 192.0, -109.0},
            {236, -15.9, -2.6, 648.0, -668.0},
            {336, -15.5, 0.7, 1050.0, -1041.0},
            {436, -15.1, 0.6, 1994.0, -1568.0},
            {536, -14.7, -1.5, 2862.0, -2114.0},
            {636, -14.6, 0.8, 3053.0, -2154.0},
            {736, -15.1, -1.8, 2726.0, -693.0},
            {836, -15.1, 1.5, 3235.0, 0.0},
            {936, -15.1, -2.6, 4038.0, -120.0},
            {1036, -15.2, 0.2, 4555.0, -319.0}
        };
        replay_start("reentry-3", samples, sizeof(samples)/sizeof(samples[0]), true);
    }
    {
        static const start_sample_t samples[] = {
            {0, -15.8, 0.1, 0, 0}, /* Last HIP_HOLD observation */
            {56, -15.8, -0.1, 85.0, 0.0},
            {156, -15.7, -0.6, 330.0, -44.0},
            {256, -15.5, -3.0, 765.0, -647.0},
            {356, -15.1, 0.5, 1368.0, -1011.0},
            {456, -14.6, 0.2, 2272.0, -1809.0},
            {556, -14.2, 0.0, 3138.0, -2648.0},
            {656, -14.0, -0.2, 3873.0, -3313.0},
            {756, -14.0, 3.0, 4538.0, -3966.0},
            {856, -13.6, -3.0, 5348.0, -4705.0},
            {956, -13.5, 0.1, 6062.0, -5527.0}
        };
        replay_start("reentry-4", samples, sizeof(samples)/sizeof(samples[0]), true);
    }
}

int main(void) {
    test_recorded_starts();
    test_launch_constraints();
    test_reversal();
    test_stop_reference();
    test_recovery_boundaries();
    test_reference_slew();
    check_rest(1810, 2.68);
    check_rest(1710, 3.325);
    check_rest(1610, 3.95);
    check_rest(172, 4.20);
    check_trim_at_reversal();
    check_position_correction();
    check_low_speed_split();
    check_creep_assist();
    test_leg_reversal();
    test_rear_staging();
    test_hold_retry();
    check_rear_launch();

    reset(0.0);
    double prev = 2.70;
    for (int i = 0; i < 8000; ++i) {
        tick(NS_RUN_MODE_PREVIEW, i < 4000 ? 1.0 : 0.0, 0.0);
        CHECK(out.lock_reason_mask == NS_LOCK_USER_DISARMED);
        CHECK(out.wheel_c620_raw_cmd[0] == 0 && out.wheel_c620_raw_cmd[1] == 0);
        if (fabs(-out.pitch_deg - prev) > 0.004 || -out.pitch_deg > 4.201 || -out.pitch_deg < 2.699) {
            CHECK(0 && "discontinuous or unbounded pitch compensation");
            break;
        }
        prev = -out.pitch_deg;
    }
    /* The calibrated reference must never shift the entry and hard tilt limits. */
    reset(0.0);
    tick(NS_RUN_MODE_BALANCE, 0.0, 14.2);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && out.wheel_out_amps[0] == 0.0);
    tick(NS_RUN_MODE_BALANCE, 0.0, 3.2);
    CHECK(out.active_mode == NS_RUN_MODE_HIP_HOLD && !out.wheel_c620_raw_cmd[0]);
    set_hips(p.hip_stand_target_sw_deg);
    for (int n=0;n<800;++n) tick(NS_RUN_MODE_HIP_HOLD,0.0,3.2);
    tick(NS_RUN_MODE_BALANCE,0.0,3.2);
    CHECK(out.active_mode == NS_RUN_MODE_BALANCE);
    tick(NS_RUN_MODE_BALANCE, 0.0, 22.2);
    CHECK((out.lock_reason_mask & NS_LOCK_TILT_EXCEEDED) && out.active_mode == NS_RUN_MODE_PREVIEW);
    CHECK(out.wheel_c620_raw_cmd[0] == 0 && out.wheel_c620_raw_cmd[1] == 0);
    tick(NS_RUN_MODE_PREVIEW, 0.0, 0.0);
    CHECK(out.lock_reason_mask == NS_LOCK_USER_DISARMED);
    CHECK(p.wheel_max_current_a == 6.5 && p.hip_kp == 90.0 && p.hip_kd == 4.2);
    /* A captured manual zero replaces the entire target until reboot. */
    reset(0.0);
    p.use_payload_trim = false;
    p.pitch_zero_trim_rad += 1.0 * NS_DEG_TO_RAD;
    tick(NS_RUN_MODE_PREVIEW, 0.0, 1.0);
    CHECK(fabs(out.pitch_deg) < 1e-9);
    reset(0.0);
    tick(NS_RUN_MODE_BALANCE, 0.0, 3.2);
    diag.channels[NS_CH_W1].last_c620.rotor_rpm = 7001;
    tick(NS_RUN_MODE_BALANCE, 0.0, 3.2);
    CHECK(out.lock_reason_mask == (NS_LOCK_OVERSPEED | NS_LOCK_FAULT_LATCHED));
    CHECK(out.active_mode == NS_RUN_MODE_PREVIEW && out.wheel_out_amps[0] == 0.0);
    diag.channels[NS_CH_W1].last_c620.rotor_rpm = 0;
    tick(NS_RUN_MODE_BALANCE, 0.0, 3.2);
    CHECK(out.active_mode == NS_RUN_MODE_PREVIEW && out.wheel_out_amps[1] == 0.0);
    printf("%d failed checks\n", failures);
    return failures != 0;
}
