#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define NS_EXPECT(cond, msg)                                                                               \
    do {                                                                                                   \
        g_tests_run += 1;                                                                                  \
        if (!(cond)) {                                                                                     \
            g_tests_failed += 1;                                                                           \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));                              \
        }                                                                                                  \
    } while (0)

#define NS_EXPECT_NEAR(actual, expected, tol, msg)                                                         \
    do {                                                                                                   \
        double _a = (double)(actual);                                                                      \
        double _e = (double)(expected);                                                                    \
        g_tests_run += 1;                                                                                  \
        if (fabs(_a - _e) > (tol)) {                                                                       \
            g_tests_failed += 1;                                                                           \
            fprintf(stderr, "[FAIL] %s:%d: %s (got %.16g, expected %.16g)\n", __FILE__, __LINE__, (msg),   \
                    _a, _e);                                                                               \
        }                                                                                                  \
    } while (0)

static ns_can_frame_t make_std_frame(uint64_t ts_us, uint32_t can_id, uint8_t dlc, const uint8_t *bytes) {
    ns_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.timestamp_us = ts_us;
    f.can_id = can_id;
    f.dlc = dlc;
    if (bytes != NULL && dlc > 0U) {
        uint8_t n = (dlc <= NS_CAN_MAX_DLC) ? dlc : NS_CAN_MAX_DLC;
        memcpy(f.data, bytes, n);
    }
    return f;
}

static void test_null_preservation_and_power_gate(void) {
    ns_vehicle_config_t cfg;
    ns_power_gate_result_t gate;
    uint32_t i;

    ns_config_init_stage07_baseline(&cfg);
    gate = ns_config_evaluate_power_gate(&cfg);

    NS_EXPECT(!gate.allow_power_output, "Stage 07 baseline must deny power output");
    NS_EXPECT(gate.uncalibrated_actuator_count == 6U, "All 6 actuators have null fields");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_PASSIVE_STAGE_LOCK) != 0U, "Passive stage lock bit");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_OUTPUT_POL) != 0U, "Missing output polarity");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_MECH_ZERO) != 0U, "Missing mechanical zero");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_KIN_SCALE) != 0U, "Missing kinematic scale");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_TRAVEL_BOUNDS) != 0U, "Missing travel bounds");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_WHEEL_RATIO) != 0U, "Missing wheel ratio");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_IMU_CALIB) != 0U, "Missing IMU calibration");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_REMOTE_VERIFY) != 0U, "Missing remote verify");
    NS_EXPECT((gate.block_mask & NS_GATE_BLOCK_MISSING_EXT_POWER_CUT) != 0U, "Missing ext power cut");

    for (i = 0U; i < NS_ACTUATOR_COUNT; ++i) {
        NS_EXPECT(!cfg.actuators[i].output_polarity.has_value, "output_polarity is null");
        NS_EXPECT(!cfg.actuators[i].encoder_mechanical_zero_rad.has_value, "zero is null");
        NS_EXPECT(!cfg.actuators[i].kinematic_scale.has_value, "kinematic_scale is null");
        NS_EXPECT(!cfg.actuators[i].travel_bounds_rad.has_value, "travel_bounds is null");
    }

    /* Even if almost everything is mocked, missing ONE hip mechanical zero must still block! */
    cfg.timeliness.passive_listen_stage = false;
    cfg.has_body_axis_mapping = true;
    cfg.has_body_imu_bias = true;
    cfg.wheel_gear_ratio_measured.has_value = true;
    cfg.wheel_gear_ratio_measured.value = 15.7647;
    cfg.loaded_wheel_radius_m.has_value = true;
    cfg.loaded_wheel_radius_m.value = 0.05;
    cfg.remote_signal_verified = true;
    cfg.remote_failsafe_verified = true;
    cfg.external_actuator_power_cut_verified = true;
    for (i = 0U; i < NS_ACTUATOR_COUNT; ++i) {
        cfg.actuators[i].output_polarity.has_value = true;
        cfg.actuators[i].output_polarity.value = 1;
        cfg.actuators[i].kinematic_scale.has_value = true;
        cfg.actuators[i].kinematic_scale.value = 1.0;
        if (cfg.actuators[i].protocol == NS_PROTO_DAMIAO_MIT) {
            cfg.actuators[i].encoder_mechanical_zero_rad.has_value = (i != NS_CH_J6);
            cfg.actuators[i].encoder_mechanical_zero_rad.value = 0.0;
            cfg.actuators[i].travel_bounds_rad.has_value = true;
            cfg.actuators[i].travel_bounds_rad.min_rad = -1.5;
            cfg.actuators[i].travel_bounds_rad.max_rad = 1.5;
        }
    }
    gate = ns_config_evaluate_power_gate(&cfg);
    NS_EXPECT(!gate.allow_power_output, "Single missing J6 zero must still block power mode");
    NS_EXPECT(gate.uncalibrated_actuator_count == 1U, "Exactly 1 actuator remains uncalibrated");
}

static void test_exact_vendor_decoding(void) {
    ns_vehicle_config_t cfg;
    ns_diag_context_t diag;
    ns_parsed_frame_t parsed;
    ns_can_frame_t f;

    /* Real frames from 07-hip-static-unpaired.csv, 07-wheel-manual-swing.csv, 03-05-joint-id-readback.txt */
    const uint8_t j3_hex[8] = {0x03, 0x60, 0xD4, 0x7F, 0xF7, 0xFF, 0x17, 0x14};
    const uint8_t j4_hex[8] = {0x04, 0x7B, 0x2E, 0x7F, 0xF7, 0xFE, 0x17, 0x14};
    const uint8_t j5_hex[8] = {0x05, 0x8C, 0x4F, 0x7F, 0xF8, 0x00, 0x17, 0x13};
    const uint8_t j6_hex[8] = {0x06, 0x62, 0x4E, 0x7F, 0xF7, 0xFF, 0x15, 0x13};
    const uint8_t w1_hex[8] = {0x1D, 0xD6, 0xFA, 0xD1, 0xFF, 0xED, 0x13, 0x00}; /* -1327 rpm = 0xFAD1 */
    const uint8_t w2_hex[8] = {0x0E, 0x14, 0x05, 0x86, 0xFF, 0xF8, 0x13, 0x00}; /* +1414 rpm = 0x0586 */
    const uint8_t j3_param_mode[8] = {0x03, 0x00, 0x33, 0x0A, 0x01, 0x00, 0x00, 0x00};
    const uint8_t j3_save_ack[4] = {0x03, 0x00, 0xAA, 0x01};

    ns_config_init_stage07_baseline(&cfg);
    ns_diag_init(&diag, &cfg);

    f = make_std_frame(545600000ULL, 0x013U, 8U, j3_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J3 static frame OK");
    NS_EXPECT(parsed.kind == NS_FRAME_DM_STATE && parsed.channel == NS_CH_J3, "J3 kind/channel");
    NS_EXPECT(parsed.payload.damiao.position_raw == 24788U, "J3 raw pos 24788");
    NS_EXPECT_NEAR(parsed.payload.damiao.position_rad, -3.0439841306172273, 1e-13, "J3 rad exact");
    NS_EXPECT_NEAR(parsed.payload.damiao.velocity_rad_s, -0.010989010989014503, 1e-13, "J3 vel exact");
    NS_EXPECT_NEAR(parsed.payload.damiao.torque_nm, -0.01318681318681314, 1e-13, "J3 torque exact");
    NS_EXPECT(parsed.payload.damiao.mos_temp_c == 23 && parsed.payload.damiao.rotor_temp_c == 20,
              "J3 temps");
    NS_EXPECT(!parsed.payload.damiao.calibrated_joint_rad.has_value, "J3 calibrated rad remains null");

    f = make_std_frame(545717000ULL, 0x014U, 8U, j4_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J4 static frame OK");
    NS_EXPECT_NEAR(parsed.payload.damiao.position_rad, -0.470550087739376, 1e-13, "J4 rad exact");

    f = make_std_frame(545823000ULL, 0x015U, 8U, j5_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J5 static frame OK");
    NS_EXPECT_NEAR(parsed.payload.damiao.position_rad, 1.2022201876859686, 1e-13, "J5 rad exact");
    NS_EXPECT_NEAR(parsed.payload.damiao.torque_nm, 0.01318681318681314, 1e-13, "J5 torque exact");

    f = make_std_frame(1276684000ULL, 0x016U, 8U, j6_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J6 static frame OK");
    NS_EXPECT_NEAR(parsed.payload.damiao.position_rad, -2.8997863736934466, 1e-13, "J6 rad exact");

    f = make_std_frame(1276685000ULL, 0x201U, 8U, w1_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "W1 C620 frame OK");
    NS_EXPECT(parsed.payload.c620.rotor_raw == 7638U, "W1 rotor_raw 7638");
    NS_EXPECT(parsed.payload.c620.rotor_rpm == -1327, "W1 rpm -1327");
    NS_EXPECT_NEAR(parsed.payload.c620.manual_forward_rotor_rpm, 1327.0, 1e-9, "W1 forward rpm +1327");
    NS_EXPECT(parsed.payload.c620.raw_current == -19, "W1 raw current -19");
    NS_EXPECT_NEAR(parsed.payload.c620.torque_current_a, -19.0 * 20.0 / 16384.0, 1e-12, "W1 current A");
    NS_EXPECT(!parsed.payload.c620.calibrated_wheel_rad_s.has_value, "W1 calibrated rad/s null");

    f = make_std_frame(1276685500ULL, 0x202U, 8U, w2_hex);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "W2 C620 frame OK");
    NS_EXPECT(parsed.payload.c620.rotor_rpm == 1414, "W2 rpm +1414");
    NS_EXPECT_NEAR(parsed.payload.c620.manual_forward_rotor_rpm, 1414.0, 1e-9, "W2 forward rpm +1414");

    /* Parameter readback frame on 0x013 must decode as DM_PARAM_REPLY without corrupting J3 pos! */
    f = make_std_frame(1276686000ULL, 0x013U, 8U, j3_param_mode);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J3 param reply OK");
    NS_EXPECT(parsed.kind == NS_FRAME_DM_PARAM_REPLY, "Classified as DM_PARAM_REPLY");
    NS_EXPECT(parsed.payload.dm_param.esc_id == 3U && parsed.payload.dm_param.rid == 0x0AU &&
                  parsed.payload.dm_param.value_u32 == 1U,
              "Decoded CTRL_MODE=1 MIT");
    NS_EXPECT_NEAR(diag.channels[NS_CH_J3].last_damiao.position_rad, -3.0439841306172273, 1e-13,
                   "Param reply did not overwrite J3 live state");

    /* Parameter save ACK (DLC=4) */
    f = make_std_frame(1276687000ULL, 0x013U, 4U, j3_save_ack);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J3 save ACK OK");
    NS_EXPECT(parsed.kind == NS_FRAME_DM_PARAM_SAVE_ACK, "Classified as DM_PARAM_SAVE_ACK");
    NS_EXPECT(diag.channels[NS_CH_J3].param_reply_frames == 2U, "J3 counted 2 param replies");
}

static void test_bad_frames_and_fault_isolation(void) {
    ns_vehicle_config_t cfg;
    ns_diag_context_t diag;
    ns_parsed_frame_t parsed;
    ns_can_frame_t f;
    ns_channel_health_t health;

    const uint8_t good_w1[8] = {0x10, 0x00, 0x00, 0x64, 0x00, 0x10, 0x18, 0x00};
    const uint8_t good_j3[8] = {0x03, 0x80, 0x00, 0x80, 0x08, 0x00, 0x17, 0x14};
    const uint8_t bad_w1_angle[8] = {0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x00}; /* 8192 > 8191 */
    const uint8_t bad_w1_curr[8] = {0x01, 0x00, 0x00, 0x00, 0x40, 0x01, 0x18, 0x00};  /* 16385 > 16384 */
    const uint8_t bad_w1_temp[8] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC8, 0x00};  /* 200 C invalid */
    const uint8_t warn_w1_hot[8] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x82, 0x01};  /* 130 C + byte7=1 */
    const uint8_t cold_w1_neg[8] = {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF6, 0x00};  /* -10 C valid */
    const uint8_t bad_j3_id[8] = {0x04, 0x80, 0x00, 0x80, 0x08, 0x00, 0x17, 0x14};    /* ID=4 on 0x013 */
    const uint8_t bad_j3_state[8] = {0x23, 0x80, 0x00, 0x80, 0x08, 0x00, 0x17, 0x14}; /* ERR=0x2 undef */
    const uint8_t bad_j3_temp[8] = {0x03, 0x80, 0x00, 0x80, 0x08, 0x00, 0xA0, 0x14};  /* 160 C invalid */
    const uint8_t bad_j3_param[8] = {0x04, 0x00, 0x33, 0x0A, 0x01, 0x00, 0x00, 0x00}; /* ESC=4 on 0x013 */
    const uint8_t fault_j3_ov[8] = {0x83, 0x80, 0x00, 0x80, 0x08, 0x00, 0x17, 0x14};  /* ERR=0x8 OV */
    const uint8_t unexp_j3_en[8] = {0x13, 0x80, 0x00, 0x80, 0x08, 0x00, 0x17, 0x14};  /* ERR=0x1 EN */

    ns_config_init_stage07_baseline(&cfg);
    ns_diag_init(&diag, &cfg);

    /* Seed W1 and J3 with clean valid frames */
    f = make_std_frame(1000ULL, 0x201U, 8U, good_w1);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "Seed W1");
    f = make_std_frame(1000ULL, 0x013U, 8U, good_j3);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "Seed J3");

    /* 1. Null arg */
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, NULL, &parsed) == NS_PARSE_ERR_NULL_ARG, "Null frame");

    /* 2. Extended ID */
    f = make_std_frame(2000ULL, 0x201U, 8U, good_w1);
    f.is_extended = true;
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_EXTENDED_ID, "Ext ID flag");
    f = make_std_frame(2000ULL, 0x18FF201U, 8U, good_w1);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_EXTENDED_ID, "29-bit ID");

    /* 3. RTR frame */
    f = make_std_frame(2000ULL, 0x201U, 8U, good_w1);
    f.is_rtr = true;
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_RTR_FRAME, "RTR frame");

    /* 4. CAN FD frame */
    f = make_std_frame(2000ULL, 0x013U, 8U, good_j3);
    f.is_fd = true;
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_FD_FRAME, "FD frame");

    /* 5. Unknown CAN IDs */
    f = make_std_frame(2000ULL, 0x200U, 8U, good_w1);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_UNKNOWN_ID, "TX ID 0x200");
    f = make_std_frame(2000ULL, 0x017U, 8U, good_j3);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_UNKNOWN_ID, "Unknown 0x017");

    /* 6. Bad DLC */
    f = make_std_frame(2000ULL, 0x201U, 7U, good_w1);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_BAD_DLC, "W1 DLC=7");
    f = make_std_frame(2000ULL, 0x013U, 6U, good_j3);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_BAD_DLC, "J3 DLC=6");
    f = make_std_frame(2000ULL, 0x013U, 9U, good_j3);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_BAD_DLC, "J3 DLC=9");

    /* 7. C620 value & temp range errors, verifying last good W1 snapshot is untouched */
    f = make_std_frame(2100ULL, 0x201U, 8U, bad_w1_angle);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_VALUE_RANGE, "W1 angle 8192");
    f = make_std_frame(2200ULL, 0x201U, 8U, bad_w1_curr);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_VALUE_RANGE, "W1 curr 16385");
    f = make_std_frame(2300ULL, 0x201U, 8U, bad_w1_temp);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_TEMP_RANGE, "W1 temp 200C");
    NS_EXPECT(diag.channels[NS_CH_W1].last_c620.rotor_raw == 0x1000U, "W1 good snapshot preserved");
    health = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 2300ULL);
    NS_EXPECT(health.quality == NS_QUALITY_FAULT, "Recent bad frame marks W1 FAULT");

    /* Valid 130 C + non-zero byte 7 clears RECENT_BAD_FRAME and yields DEGRADED warning */
    f = make_std_frame(2400ULL, 0x201U, 8U, warn_w1_hot);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "W1 130C valid");
    NS_EXPECT(parsed.payload.c620.temperature_c == 130, "130C not sign-flipped");
    health = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 2400ULL);
    NS_EXPECT(health.quality == NS_QUALITY_DEGRADED, "130C + reserved byte7 => DEGRADED");

    /* Sub-zero -10 C clean frame restores W1 to GOOD */
    f = make_std_frame(2500ULL, 0x201U, 8U, cold_w1_neg);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "W1 -10C valid");
    NS_EXPECT(parsed.payload.c620.temperature_c == -10, "W1 -10C decoded");
    health = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 2500ULL);
    NS_EXPECT(health.quality == NS_QUALITY_GOOD, "Clean frame restores W1 GOOD");

    /* 8. Damiao ID mismatch, invalid state, bad temp, fault state, unexpected enabled */
    f = make_std_frame(2100ULL, 0x013U, 8U, bad_j3_id);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_ID_MISMATCH, "J3 ID=4");
    f = make_std_frame(2150ULL, 0x013U, 8U, bad_j3_param);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_ID_MISMATCH, "J3 param ID=4");
    f = make_std_frame(2200ULL, 0x013U, 8U, bad_j3_state);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_INVALID_STATE, "J3 ERR=0x2");
    f = make_std_frame(2300ULL, 0x013U, 8U, bad_j3_temp);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_ERR_TEMP_RANGE, "J3 MOS 160C");

    /* Overvoltage fault nibble 0x8 */
    f = make_std_frame(2400ULL, 0x013U, 8U, fault_j3_ov);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J3 fault frame parses");
    health = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_J3, 2400ULL);
    NS_EXPECT(health.quality == NS_QUALITY_FAULT && (health.quality_flags & NS_QF_ACTUATOR_FAULT) != 0U,
              "J3 overvoltage => FAULT");

    /* Unexpected ENABLED (0x1) while passive_listen_stage == true */
    f = make_std_frame(2500ULL, 0x013U, 8U, unexp_j3_en);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, &parsed) == NS_PARSE_OK, "J3 enabled frame parses");
    health = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_J3, 2500ULL);
    NS_EXPECT(health.quality == NS_QUALITY_FAULT && (health.quality_flags & NS_QF_UNEXPECTED_ENABLED) != 0U,
              "Unexpected ENABLED in Stage 07 => FAULT");

    NS_EXPECT(diag.total_bad_frames == 17U, "All 17 injected bad frames counted");
}

static void test_timeliness_monotonicity_and_unwrap(void) {
    ns_vehicle_config_t cfg;
    ns_diag_context_t diag;
    ns_can_frame_t f;
    ns_channel_health_t h;
    uint8_t w1_a[8] = {0x1F, 0xA4, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00}; /* 8100 */
    uint8_t w1_b[8] = {0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00}; /* 100 (+1 wrap) */

    ns_config_init_stage07_baseline(&cfg);
    ns_diag_init(&diag, &cfg);

    /* Unseen channel */
    h = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 10000ULL);
    NS_EXPECT(h.timeliness == NS_TIMELINESS_NEVER_SEEN && h.quality == NS_QUALITY_UNSEEN, "Unseen");

    /* Fresh -> Warn -> Stale on W1 (thresholds 5 ms / 25 ms) */
    f = make_std_frame(10000ULL, 0x201U, 8U, w1_a);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, NULL) == NS_PARSE_OK, "W1 t=10ms");

    h = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 13000ULL); /* age 3 ms */
    NS_EXPECT(h.timeliness == NS_TIMELINESS_FRESH && h.quality == NS_QUALITY_GOOD, "Fresh @ 3ms");

    h = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 22000ULL); /* age 12 ms */
    NS_EXPECT(h.timeliness == NS_TIMELINESS_WARN && h.quality == NS_QUALITY_DEGRADED, "Warn @ 12ms");

    h = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 40000ULL); /* age 30 ms */
    NS_EXPECT(h.timeliness == NS_TIMELINESS_STALE && h.quality == NS_QUALITY_STALE, "Stale @ 30ms");

    /* Forward wrap 8100 -> 100 */
    f = make_std_frame(11000ULL, 0x201U, 8U, w1_b);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, NULL) == NS_PARSE_OK, "W1 wrap +1");
    NS_EXPECT(diag.channels[NS_CH_W1].wrap_turn_count == 1, "Wrap turn +1");

    /* Non-monotonic timestamp (9 ms < 11 ms) */
    f = make_std_frame(9000ULL, 0x201U, 8U, w1_a);
    NS_EXPECT(ns_diag_ingest_frame(&diag, &cfg, &f, NULL) == NS_PARSE_OK, "W1 non-monotonic");
    NS_EXPECT(diag.channels[NS_CH_W1].non_monotonic_count == 1U, "Counted non-monotonic ts");
    h = ns_diag_evaluate_channel(&diag, &cfg, NS_CH_W1, 12000ULL);
    NS_EXPECT(h.quality == NS_QUALITY_DEGRADED && (h.quality_flags & NS_QF_NON_MONOTONIC_TIME) != 0U,
              "Non-monotonic => DEGRADED");

    /* Poll cancel event on J5 */
    ns_diag_record_poll_cancel(&diag, NS_CH_J5, 20000ULL);
    NS_EXPECT(diag.channels[NS_CH_J5].poll_cancel_count == 1U && diag.total_poll_cancels == 1U,
              "Recorded poll cancel on J5");

    /* Candidate 320mm zero preview + J6 2*pi power-on wrap reconciliation */
    {
        double sw_j5 = 0.0, urdf_j5 = 0.0;
        double sw_j6 = 0.0, urdf_j6 = 0.0;
        double c140_j3 = 0.0, c140_j6 = 0.0;
        ns_preview_candidate_hip_angle(-2.498093, -1.431487, +1, 105.242899, &c140_j3, NULL);
        ns_preview_candidate_hip_angle(1.424620, 1.706912, -1, 32.060138, &c140_j6, NULL);
        NS_EXPECT_NEAR(c140_j3, -61.1120, 0.01, "Workbook J3 140mm delta -61.11 deg");
        NS_EXPECT_NEAR(c140_j6, +16.1741, 0.01, "Workbook J6 140mm delta +16.17 deg");

        /* At 05:23 start: J5=+1.486801, J6=-2.623217 (wrapped across +pi on power-up) */
        ns_preview_candidate_hip_angle(1.48680095, -0.463302, -1, 105.242899, &sw_j5, &urdf_j5);
        ns_preview_candidate_hip_angle(-2.62321660, 1.706912, -1, 32.060138, &sw_j6, &urdf_j6);
        NS_EXPECT_NEAR(sw_j5, -111.7327, 0.02, "J5 05:23 rel 320mm -111.73 deg");
        NS_EXPECT_NEAR(sw_j6, -111.9026, 0.02, "J6 05:23 rel 320mm -111.90 deg (2*pi wrap fixed)");
        NS_EXPECT(fabs(sw_j5 - sw_j6) < 0.20, "J5/J6 05:23 phase consistent within 0.2 deg");
    }
}

int main(void) {
    printf("=== Northstar Read-Only Protocol & Diagnostic Self-Test ===\n");
    test_null_preservation_and_power_gate();
    test_exact_vendor_decoding();
    test_bad_frames_and_fault_isolation();
    test_timeliness_monotonicity_and_unwrap();

    printf("Executed %d assertions, failed %d.\n", g_tests_run, g_tests_failed);
    if (g_tests_failed != 0) {
        return 1;
    }
    printf("ALL TESTS PASSED.\n");
    return 0;
}
