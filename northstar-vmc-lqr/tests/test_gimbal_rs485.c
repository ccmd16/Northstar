#include "northstar/ns_feeder.h"
#include "northstar/ns_gimbal_yaw.h"
#include "northstar/ns_rs485_rt.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fails = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        g_fails++; \
    } \
} while (0)

static void test_rs485_codec_and_parser(void) {
    static const uint8_t vec[9] = "123456789";
    CHECK(ns_rs485_crc16(vec, 9U) == 0x29B1U, "CRC-16/CCITT-FALSE vector must be 0x29B1");

    ns_rs485_master_msg_t m_in, m_out;
    uint8_t wire_m[NS_RS485_MASTER_SIZE];
    memset(&m_in, 0, sizeof(m_in));
    m_in.seq                = 42U;
    m_in.robot_mode         = (uint8_t)NS_RMODE_TRACK_FIRE;
    m_in.flags              = NS_MFLAG_GIMBAL_ALLOW | NS_MFLAG_YAW_RUNNING | NS_MFLAG_RC_FRESH;
    m_in.rc_pitch_stick     = -321;
    m_in.rc_yaw_stick       = 456;
    m_in.yaw_rel_rad        = 0.75f;
    m_in.yaw_motor_vel_rads = -1.25f;
    m_in.chassis_omega_rads = 3.5f;
    m_in.lower_time_ms      = 123456UL;
    m_in.feeder_rpm         = 9800;
    m_in.feeder_flags       = NS_FFLAG_ONLINE | NS_FFLAG_FEEDING;
    m_in.yaw_state          = 0x21U;

    ns_rs485_encode_master(&m_in, wire_m);
    CHECK(ns_rs485_decode_master(wire_m, &m_out), "Master frame roundtrip decode");
    CHECK(m_out.seq == 42U && m_out.robot_mode == (uint8_t)NS_RMODE_TRACK_FIRE, "Master header fields");
    CHECK(m_out.rc_pitch_stick == -321 && m_out.rc_yaw_stick == 456, "Master sticks");
    CHECK(fabsf(m_out.yaw_rel_rad - 0.75f) < 1e-6f, "Master yaw_rel");
    CHECK(fabsf(m_out.chassis_omega_rads - 3.5f) < 1e-6f, "Master chassis_omega");
    CHECK(m_out.lower_time_ms == 123456UL && m_out.feeder_rpm == 9800, "Master time/feeder");

    /* Flip a single bit -> must reject */
    wire_m[12] ^= 0x04U;
    CHECK(!ns_rs485_decode_master(wire_m, &m_out), "Master single-bit flip rejected");
    wire_m[12] ^= 0x04U;

    /* Slave frame + stream parser with leading garbage */
    ns_rs485_slave_msg_t s_in, s_out;
    uint8_t wire_s[NS_RS485_SLAVE_SIZE];
    memset(&s_in, 0, sizeof(s_in));
    s_in.echo_seq           = 42U;
    s_in.upper_flags        = NS_UFLAG_IMU_VALID | NS_UFLAG_PITCH_RUNNING | NS_UFLAG_FRIC_READY | NS_UFLAG_VIS_TRACKING;
    s_in.yaw_cmd_mode       = (uint8_t)NS_YAW_CMD_WORLD_TRACK;
    s_in.head_yaw_rad       = -0.5f;
    s_in.head_yaw_rate_rads = 1.2f;
    s_in.yaw_target_rad     = -0.4f;
    s_in.yaw_vel_ff_rads    = 0.8f;
    s_in.yaw_acc_ff_rads2   = -2.5f;
    s_in.pitch_enc_rad      = 0.12f;
    s_in.fric_rpm_avg       = 5800;

    ns_rs485_encode_slave(&s_in, wire_s);
    ns_rs485_parser_t p;
    ns_rs485_parser_init(&p);
    CHECK(ns_rs485_parser_feed(&p, 0xFFU, 10U, NULL, &s_out) == 0U, "Noise byte ignored");
    CHECK(ns_rs485_parser_feed(&p, 0x5AU, 10U, NULL, &s_out) == 0U, "Fake SOF0");
    CHECK(ns_rs485_parser_feed(&p, 0x00U, 10U, NULL, &s_out) == 0U, "Bad SOF1 resyncs");
    uint8_t got = 0U;
    for (unsigned i = 0U; i < NS_RS485_SLAVE_SIZE; ++i) {
        got = ns_rs485_parser_feed(&p, wire_s[i], 10U, NULL, &s_out);
    }
    CHECK(got == NS_RS485_TYPE_SLAVE, "Parser extracted slave frame after noise");
    CHECK(s_out.echo_seq == 42U && s_out.fric_rpm_avg == 5800, "Parsed slave fields");
    CHECK(fabsf(s_out.yaw_target_rad - (-0.4f)) < 1e-6f, "Parsed slave yaw_target");
}

static void test_crsf_gimbal_mapping(void) {
    uint16_t ch[16];
    for (unsigned i = 0U; i < 16U; ++i) ch[i] = 992U;
    ch[5] = 200U;  /* CH6 low = manual */
    ch[9] = 1700U; /* CH10 high at power-on -> MUST BE LATCHED OUT! */

    bool fire_low = false;
    ns_crsf_gimbal_cmd_t cmd;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(!fire_low, "CH10 high at boot does not set low latch");
    CHECK(cmd.mode == NS_RMODE_NORMAL, "CH10 high without low latch stays NORMAL (no shooter!)");

    /* Lower CH10 once -> latch armed */
    ch[9] = 200U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(fire_low && cmd.mode == NS_RMODE_NORMAL, "CH10 low sets latch");

    /* CH10 mid + CH6 low -> MANUAL_FRIC */
    ch[9] = 992U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(cmd.mode == NS_RMODE_MANUAL_FRIC, "CH6 low + CH10 mid -> MANUAL_FRIC");

    /* CH10 high + CH6 low -> MANUAL_FEED */
    ch[9] = 1700U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(cmd.mode == NS_RMODE_MANUAL_FEED, "CH6 low + CH10 high -> MANUAL_FEED");

    /* CH6 mid + CH10 low -> NORMAL_TRACK */
    ch[5] = 992U; ch[9] = 200U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(cmd.mode == NS_RMODE_NORMAL_TRACK, "CH6 mid + CH10 low -> NORMAL_TRACK");

    /* CH6 high + CH10 high -> TRACK_FIRE */
    ch[5] = 1700U; ch[9] = 1700U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(cmd.mode == NS_RMODE_TRACK_FIRE, "CH6 high + CH10 high -> TRACK_FIRE");

    /* CH3 / CH4 stick scaling */
    ch[2] = 1811U; ch[3] = 172U;
    ns_crsf_decode_gimbal(ch, true, true, false, false, &fire_low, &cmd);
    CHECK(cmd.pitch_stick > 640 && cmd.yaw_stick < -640, "CH3/CH4 stick full deflection");

    /* Hard E-stop forces SAFE */
    ns_crsf_decode_gimbal(ch, true, true, true, false, &fire_low, &cmd);
    CHECK(cmd.mode == NS_RMODE_SAFE && !cmd.gimbal_allow, "Hard estop forces SAFE");
}

static void build_dm_rx(uint8_t esc_id, uint8_t state, uint16_t pos, uint16_t vel, uint16_t trq, uint8_t out[8]) {
    out[0] = (uint8_t)((state << 4U) | (esc_id & 0x0FU));
    out[1] = (uint8_t)(pos >> 8U);
    out[2] = (uint8_t)(pos & 0xFFU);
    out[3] = (uint8_t)(vel >> 4U);
    out[4] = (uint8_t)(((vel & 0x0FU) << 4U) | ((trq >> 8U) & 0x0FU));
    out[5] = (uint8_t)(trq & 0xFFU);
    out[6] = 30U;
    out[7] = 35U;
}

static void test_yaw_controller(void) {
    ns_gimbal_yaw_t y;
    ns_gimbal_yaw_init(&y);

    uint8_t rx[8];
    ns_can_frame_t tx;
    ns_gimbal_yaw_in_t in;
    memset(&in, 0, sizeof(in));

    /* Feed disabled status from ESC 8 (0x018) */
    build_dm_rx(8U, 0U, NS_YAW_FORWARD_RAW, 2048U, 2048U, rx);
    CHECK(ns_gimbal_yaw_on_can_rx(&y, rx, 100U), "Yaw RX accepted for ESC 8");
    CHECK(fabsf(y.yaw_rel_rad) < 1e-4f, "Yaw rel zero at forward raw");

    /* Request enable with Upper online + IMU valid */
    in.now_ms             = 102U;
    in.allow_enable       = true;
    in.upper_online       = true;
    in.robot_mode         = NS_RMODE_NORMAL_TRACK;
    in.chassis_omega_rads = 2.0f;
    in.upper.upper_flags  = NS_UFLAG_IMU_VALID | NS_UFLAG_PITCH_RUNNING;
    in.upper.yaw_cmd_mode = (uint8_t)NS_YAW_CMD_WORLD_TRACK;
    in.upper.head_yaw_rad = 0.0f;
    in.upper.yaw_target_rad = 0.2f;
    in.upper.yaw_vel_ff_rads = 0.5f;

    CHECK(ns_gimbal_yaw_step(&y, &in, &tx), "Yaw sends enable 0xFC");
    CHECK(tx.can_id == NS_YAW_ESC_ID && tx.data[7] == 0xFCU, "Yaw enable frame is 0x008 0xFC");

    /* Motor confirms enabled (state=1) */
    build_dm_rx(8U, 1U, NS_YAW_FORWARD_RAW, 2048U, 2048U, rx);
    CHECK(ns_gimbal_yaw_on_can_rx(&y, rx, 104U), "Yaw enabled feedback");
    in.now_ms = 104U;
    CHECK(ns_gimbal_yaw_step(&y, &in, &tx), "Yaw sends MIT control frame");
    CHECK(y.phase == NS_YAW_PHASE_RUNNING, "Yaw reached RUNNING");
    CHECK(tx.can_id == NS_YAW_ESC_ID && tx.data[0] == 0x80U, "Yaw MIT frame format (Kp=0)");
    CHECK(y.world_ref_rads > 2.0f && y.torque_cmd_nm > 0.0f, "Positive world error drives positive torque");

    /* Upper offline -> must immediately request disable 0xFD */
    in.now_ms = 106U;
    in.upper_online = false;
    CHECK(ns_gimbal_yaw_step(&y, &in, &tx), "Yaw sends disable on RS485 loss");
    CHECK(tx.can_id == NS_YAW_ESC_ID && tx.data[7] == 0xFDU, "Yaw disable frame 0xFD");
}

static void test_feeder_controller(void) {
    ns_feeder_t f;
    ns_feeder_init(&f);
    uint8_t rx[8] = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    ns_can_frame_t tx;
    ns_feeder_in_t in;
    memset(&in, 0, sizeof(in));

    CHECK(ns_feeder_on_can_rx(&f, rx, 100U), "Feeder RX accepted");
    in.now_ms             = 104U;
    in.allow_enable       = true;
    in.upper_online       = true;
    in.yaw_running        = true;
    in.pitch_running      = true;
    in.fric_ready_to_fire = true;
    in.vision_tracking    = true;
    in.robot_mode         = NS_RMODE_TRACK_FIRE;

    /* Run several 4 ms steps with zero movement -> should ramp positive then detect stall and reverse! */
    bool saw_pos = false;
    bool saw_rev = false;
    for (uint32_t t = 104U; t <= 420U; t += 4U) {
        ns_feeder_on_can_rx(&f, rx, t);
        in.now_ms = t;
        if (ns_feeder_step(&f, &in, &tx)) {
            CHECK(tx.can_id == NS_FEEDER_CAN_TX_ID, "Feeder TX ID is 0x1FF");
            CHECK(tx.data[0] == 0U && tx.data[1] == 0U && tx.data[2] == 0U && tx.data[3] == 0U,
                  "Feeder uses slot 3 (ID 7) only");
            int16_t cmd_slot3 = (int16_t)(((uint16_t)tx.data[4] << 8U) | tx.data[5]);
            if (cmd_slot3 > 500)  saw_pos = true;
            if (cmd_slot3 < -200) saw_rev = true;
        }
    }
    CHECK(saw_pos, "Feeder ramps positive current in slot 3");
    CHECK(saw_rev, "Feeder detects stall and reverses automatically");

    /* Drop friction ready -> immediate zero command */
    in.now_ms = 424U;
    in.fric_ready_to_fire = false;
    CHECK(ns_feeder_step(&f, &in, &tx), "Feeder sends zero on friction drop");
    CHECK(tx.data[4] == 0U && tx.data[5] == 0U, "Feeder zero current on interlock drop");
}

int main(void) {
    test_rs485_codec_and_parser();
    test_crsf_gimbal_mapping();
    test_yaw_controller();
    test_feeder_controller();
    if (g_fails == 0) {
        printf("PASS: test_gimbal_rs485 (all tests passed)\n");
        return 0;
    }
    fprintf(stderr, "FAILED: %d failure(s)\n", g_fails);
    return 1;
}
