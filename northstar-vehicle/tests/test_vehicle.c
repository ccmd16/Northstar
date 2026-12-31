/* Synthetic numbers are deliberately small. These values are not vehicle calibration. */
#include "northstar/ns_vehicle.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr)                                                                                        \
    do {                                                                                                   \
        if (!(expr)) {                                                                                     \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr);                                     \
            exit(1);                                                                                       \
        }                                                                                                  \
    } while (0)
#define NEAR(a, b) CHECK(fabs((a) - (b)) < 1e-8)

static const ns_vehicle_profile_t fixture = {
    .input_timeout_ms = 25,
    .feedback_timeout_ms = 18,
    .service_timeout_ms = 100,
    .max_step_ms = 15,
    .gimbal = {.yaw = {-1, 1, 2}, .pitch = {-0.5, 0.5, 1}},
    .friction = {.max_rpm = 100, .rate_rpm_s = 200, .tolerance_rpm = 1, .dwell_ms = 30},
};

static void test_axes(void) {
    ns_gimbal_state_t state = {0};
    ns_gimbal_angles_t measured = {0.3, 0.1}, desired = {2, -2};
    CHECK(ns_gimbal_preview(&state, &fixture.gimbal, measured, desired, 0.01));
    NEAR(state.reference.yaw_rad, 0.3);
    NEAR(state.reference.pitch_rad, 0.1);
    CHECK(ns_gimbal_preview(&state, &fixture.gimbal, measured, desired, 0.01));
    NEAR(state.reference.yaw_rad, 0.32);
    NEAR(state.reference.pitch_rad, 0.09);
    for (int k = 0; k < 100; k++)
        CHECK(ns_gimbal_preview(&state, &fixture.gimbal, measured, desired, 0.01));
    NEAR(state.reference.yaw_rad, 1);
    NEAR(state.reference.pitch_rad, -0.5);
    desired.yaw_rad = NAN;
    CHECK(!ns_gimbal_preview(&state, &fixture.gimbal, measured, desired, 0.01));
    CHECK(!state.tracking);
    desired.yaw_rad = 0;
    measured.pitch_rad = -0.501;
    CHECK(!ns_gimbal_preview(&state, &fixture.gimbal, measured, desired, 0.01));
}

static void test_friction(void) {
    ns_friction_state_t state = {0};
    ns_friction_feedback_t fb = {10, 10};
    uint32_t now = UINT32_MAX - 54U;
    for (int i = 1; i <= 8; i++) {
        CHECK(ns_friction_preview(&state, &fixture.friction, fb, 10, now, 0.01));
        NEAR(state.reference_rpm, i < 5 ? 2.0 * i : 10.0);
        CHECK(state.settled == (i == 8));
        now += 10;
    }
    CHECK(ns_friction_preview(&state, &fixture.friction, fb, 10.5, now, 0.01));
    CHECK(!state.settled);
    fb.right_rpm = 4;
    CHECK(ns_friction_preview(&state, &fixture.friction, fb, 10.5, now + 40, 0.01));
    CHECK(!state.in_band && !state.settled);
    fb.left_rpm = INFINITY;
    CHECK(!ns_friction_preview(&state, &fixture.friction, fb, 10, now + 50, 0.01));
    NEAR(state.reference_rpm, 0);
    fb = (ns_friction_feedback_t){0};
    CHECK(!ns_friction_preview(&state, &fixture.friction, fb, 101, now + 60, 0.01));
    CHECK(ns_friction_preview(&state, &fixture.friction, fb, 0, now + 70, 0.01));
    CHECK(!state.settled);
}

static void test_status(void) {
    ns_sample_time_t stamp = {UINT32_MAX - 4U, true};
    CHECK(ns_sample_fresh(stamp, 5, 10));
    CHECK(!ns_sample_fresh(stamp, 6, 10));
    CHECK(!ns_sample_fresh(stamp, UINT32_MAX - 5U, 10));
    CHECK(!ns_sample_fresh(stamp, 5, 0));
    ns_power_sample_t power = {stamp, 5, 7};
    NEAR(ns_power_status(power, 5, 10).headroom_w, -2);
    power.measured_w = NAN;
    CHECK(!ns_power_status(power, 5, 10).valid);
    ns_referee_sample_t referee = {stamp, true, true};
    CHECK(!ns_referee_status(referee, 6, 10).gimbal_allowed);
    ns_feeder_sample_t feeder = {stamp, true, true};
    CHECK(ns_feeder_status(feeder, 5, 10) == NS_FEEDER_FAULT);
    CHECK(ns_feeder_status(feeder, 6, 10) == NS_FEEDER_UNKNOWN);
    feeder.fault = false;
    CHECK(ns_feeder_status(feeder, 5, 10) == NS_FEEDER_BUSY);
    feeder.moving = false;
    CHECK(ns_feeder_status(feeder, 5, 10) == NS_FEEDER_IDLE);
}

static ns_vehicle_state_t state;
static ns_vehicle_request_t req;
static ns_vehicle_feedback_t fb;
static ns_balance_output_t chassis;
static uint32_t clock_ms;

static ns_vehicle_preview_t tick(const ns_vehicle_profile_t *profile) {
    clock_ms += 10;
    req.stamp.at_ms = fb.chassis_time.at_ms = fb.gimbal_time.at_ms = fb.friction_time.at_ms = clock_ms;
    fb.power.stamp.at_ms = fb.referee.stamp.at_ms = fb.feeder.stamp.at_ms = clock_ms;
    unsigned char before[sizeof chassis];
    memcpy(before, &chassis, sizeof chassis);
    ns_vehicle_preview_t out = ns_vehicle_preview(&state, profile, &chassis, &req, &fb, clock_ms);
    CHECK(memcmp(before, &chassis, sizeof chassis) == 0);
    return out;
}

static ns_vehicle_preview_t start(void) {
    req.spin_wheels = req.track_gimbal = false;
    tick(&fixture);
    req.spin_wheels = req.track_gimbal = true;
    ns_vehicle_preview_t out = tick(&fixture);
    CHECK(out.gimbal_valid && out.friction_valid);
    return out;
}

static void test_vehicle(void) {
    ns_sample_time_t good = {0, true};
    req = (ns_vehicle_request_t){.stamp = good, .wheel_rpm = 10, .gimbal = {0.5, 0.1}};
    fb = (ns_vehicle_feedback_t){
        .chassis_time = good,
        .gimbal_time = good,
        .friction_time = good,
        .referee = {good, true, true},
        .power = {good, 50, 15},
        .feeder = {good, false, false},
    };
    chassis = (ns_balance_output_t){
        .active_mode = NS_RUN_MODE_BALANCE, .enabled_mask = 15, .wheel_c620_raw_cmd = {34, -50}};
    ns_vehicle_preview_t out = tick(&ns_vehicle_defaults);
    CHECK((out.gimbal_block & NS_PREVIEW_CONFIG) && (out.friction_block & NS_PREVIEW_CONFIG));
    req.track_gimbal = req.spin_wheels = true;
    out = tick(&fixture);
    CHECK((out.gimbal_block & NS_PREVIEW_REARM) && (out.friction_block & NS_PREVIEW_REARM));
    start();
    fb.referee.friction_allowed = false;
    out = tick(&fixture);
    CHECK(out.gimbal_valid && !out.friction_valid && (out.friction_block & NS_PREVIEW_REFEREE));
    fb.referee.friction_allowed = true;
    CHECK(tick(&fixture).friction_block & NS_PREVIEW_REARM);
    start();
    fb.gimbal_time.valid = false;
    out = tick(&fixture);
    CHECK((out.gimbal_block & NS_PREVIEW_FEEDBACK) && out.friction_valid);
    fb.gimbal_time.valid = true;
    start();
    req.stop = true;
    out = tick(&fixture);
    CHECK(!out.gimbal_valid && !out.friction_valid && out.friction_reference_rpm == 0);
    req.stop = false;
    CHECK(tick(&fixture).gimbal_block & NS_PREVIEW_REARM);
    start();
    chassis.active_mode = NS_RUN_MODE_HIP_HOLD;
    CHECK(tick(&fixture).friction_block & NS_PREVIEW_CHASSIS);
    chassis.active_mode = NS_RUN_MODE_BALANCE;
    start();
    chassis.enabled_mask = 7;
    CHECK(tick(&fixture).gimbal_block & NS_PREVIEW_CHASSIS);
    chassis.enabled_mask = 15;
    start();
    fb.power.measured_w = 50;
    CHECK(tick(&fixture).friction_block & NS_PREVIEW_POWER);
    fb.power.measured_w = 20;
    start();
    clock_ms += 40;
    CHECK(tick(&fixture).gimbal_block & NS_PREVIEW_TIMING);
    start();
    req.stamp.valid = false;
    CHECK(tick(&fixture).friction_block & NS_PREVIEW_INPUT);
    CHECK(ns_vehicle_preview(&state, &fixture, NULL, &req, &fb, clock_ms).gimbal_block & NS_PREVIEW_INPUT);
}

int main(void) {
    test_axes();
    test_friction();
    test_status();
    test_vehicle();
    puts(
        "Vehicle preview: independent permissions, timing, limits, feedback and read-only chassis passed.");
    return 0;
}
