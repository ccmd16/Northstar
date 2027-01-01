#include "northstar/ns_rs485_rt.h"

#include <math.h>
#include <string.h>

static uint16_t rd_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

static int16_t rd_i16_le(const uint8_t *p) {
    return (int16_t)rd_u16_le(p);
}

static uint32_t rd_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static float rd_f32_le(const uint8_t *p) {
    uint32_t bits = rd_u32_le(p);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static void wr_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8U);
}

static void wr_i16_le(uint8_t *p, int16_t v) {
    wr_u16_le(p, (uint16_t)v);
}

static void wr_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static void wr_f32_le(uint8_t *p, float v) {
    uint32_t bits = 0U;
    if (!isfinite(v)) {
        v = 0.0f;
    }
    memcpy(&bits, &v, sizeof(bits));
    wr_u32_le(p, bits);
}

uint16_t ns_rs485_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    size_t i;
    for (i = 0U; i < len; ++i) {
        unsigned b;
        crc ^= (uint16_t)data[i] << 8U;
        for (b = 0U; b < 8U; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

void ns_rs485_encode_master(const ns_rs485_master_msg_t *msg,
                            uint8_t out[NS_RS485_MASTER_SIZE]) {
    uint16_t crc;
    memset(out, 0, NS_RS485_MASTER_SIZE);
    out[0] = NS_RS485_SOF0;
    out[1] = NS_RS485_SOF1;
    out[2] = NS_RS485_TYPE_MASTER;
    if (msg != NULL) {
        out[3]  = msg->seq;
        out[4]  = msg->robot_mode;
        out[5]  = msg->flags;
        wr_i16_le(&out[6],  msg->rc_pitch_stick);
        wr_i16_le(&out[8],  msg->rc_yaw_stick);
        wr_f32_le(&out[10], msg->yaw_rel_rad);
        wr_f32_le(&out[14], msg->yaw_motor_vel_rads);
        wr_f32_le(&out[18], msg->chassis_omega_rads);
        wr_u32_le(&out[22], msg->lower_time_ms);
        wr_i16_le(&out[26], msg->feeder_rpm);
        out[28] = msg->feeder_flags;
        out[29] = msg->yaw_state;
    }
    crc = ns_rs485_crc16(out, NS_RS485_MASTER_SIZE - 2U);
    wr_u16_le(&out[NS_RS485_MASTER_SIZE - 2U], crc);
}

bool ns_rs485_decode_master(const uint8_t in[NS_RS485_MASTER_SIZE],
                            ns_rs485_master_msg_t *out) {
    ns_rs485_master_msg_t m;
    if (in == NULL || out == NULL) {
        return false;
    }
    if (in[0] != NS_RS485_SOF0 || in[1] != NS_RS485_SOF1 || in[2] != NS_RS485_TYPE_MASTER) {
        return false;
    }
    if (ns_rs485_crc16(in, NS_RS485_MASTER_SIZE - 2U) != rd_u16_le(&in[NS_RS485_MASTER_SIZE - 2U])) {
        return false;
    }
    m.seq                = in[3];
    m.robot_mode         = in[4];
    m.flags              = in[5];
    m.rc_pitch_stick     = rd_i16_le(&in[6]);
    m.rc_yaw_stick       = rd_i16_le(&in[8]);
    m.yaw_rel_rad        = rd_f32_le(&in[10]);
    m.yaw_motor_vel_rads = rd_f32_le(&in[14]);
    m.chassis_omega_rads = rd_f32_le(&in[18]);
    m.lower_time_ms      = rd_u32_le(&in[22]);
    m.feeder_rpm         = rd_i16_le(&in[26]);
    m.feeder_flags       = in[28];
    m.yaw_state          = in[29];
    if (!isfinite(m.yaw_rel_rad) || !isfinite(m.yaw_motor_vel_rads) || !isfinite(m.chassis_omega_rads)) {
        return false;
    }
    *out = m;
    return true;
}

void ns_rs485_encode_slave(const ns_rs485_slave_msg_t *msg,
                           uint8_t out[NS_RS485_SLAVE_SIZE]) {
    uint16_t crc;
    memset(out, 0, NS_RS485_SLAVE_SIZE);
    out[0] = NS_RS485_SOF0;
    out[1] = NS_RS485_SOF1;
    out[2] = NS_RS485_TYPE_SLAVE;
    if (msg != NULL) {
        out[3]  = msg->echo_seq;
        out[4]  = msg->upper_flags;
        out[5]  = msg->yaw_cmd_mode;
        wr_f32_le(&out[6],  msg->head_yaw_rad);
        wr_f32_le(&out[10], msg->head_yaw_rate_rads);
        wr_f32_le(&out[14], msg->yaw_target_rad);
        wr_f32_le(&out[18], msg->yaw_vel_ff_rads);
        wr_f32_le(&out[22], msg->yaw_acc_ff_rads2);
        wr_f32_le(&out[26], msg->pitch_enc_rad);
        wr_i16_le(&out[30], msg->fric_rpm_avg);
        out[32] = msg->upper_faults;
        out[33] = msg->reserved;
    }
    crc = ns_rs485_crc16(out, NS_RS485_SLAVE_SIZE - 2U);
    wr_u16_le(&out[NS_RS485_SLAVE_SIZE - 2U], crc);
}

bool ns_rs485_decode_slave(const uint8_t in[NS_RS485_SLAVE_SIZE],
                           ns_rs485_slave_msg_t *out) {
    ns_rs485_slave_msg_t s;
    if (in == NULL || out == NULL) {
        return false;
    }
    if (in[0] != NS_RS485_SOF0 || in[1] != NS_RS485_SOF1 || in[2] != NS_RS485_TYPE_SLAVE) {
        return false;
    }
    if (ns_rs485_crc16(in, NS_RS485_SLAVE_SIZE - 2U) != rd_u16_le(&in[NS_RS485_SLAVE_SIZE - 2U])) {
        return false;
    }
    s.echo_seq           = in[3];
    s.upper_flags        = in[4];
    s.yaw_cmd_mode       = in[5];
    s.head_yaw_rad       = rd_f32_le(&in[6]);
    s.head_yaw_rate_rads = rd_f32_le(&in[10]);
    s.yaw_target_rad     = rd_f32_le(&in[14]);
    s.yaw_vel_ff_rads    = rd_f32_le(&in[18]);
    s.yaw_acc_ff_rads2   = rd_f32_le(&in[22]);
    s.pitch_enc_rad      = rd_f32_le(&in[26]);
    s.fric_rpm_avg       = rd_i16_le(&in[30]);
    s.upper_faults       = in[32];
    s.reserved           = in[33];
    if (!isfinite(s.head_yaw_rad) || !isfinite(s.head_yaw_rate_rads) ||
        !isfinite(s.yaw_target_rad) || !isfinite(s.yaw_vel_ff_rads) ||
        !isfinite(s.yaw_acc_ff_rads2) || !isfinite(s.pitch_enc_rad)) {
        return false;
    }
    *out = s;
    return true;
}

void ns_rs485_parser_init(ns_rs485_parser_t *p) {
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));
}

static void parser_resync(ns_rs485_parser_t *p) {
    uint8_t next = 1U;
    while (next < p->len && p->buf[next] != NS_RS485_SOF0) {
        ++next;
    }
    if (next < p->len) {
        uint8_t rem = (uint8_t)(p->len - next);
        uint8_t i;
        for (i = 0U; i < rem; ++i) {
            p->buf[i] = p->buf[next + i];
        }
        p->len = rem;
    } else {
        p->len = 0U;
    }
}

uint8_t ns_rs485_parser_feed(ns_rs485_parser_t *p,
                             uint8_t byte,
                             uint32_t now_ms,
                             ns_rs485_master_msg_t *out_master,
                             ns_rs485_slave_msg_t *out_slave) {
    if (p == NULL) {
        return 0U;
    }
    if (p->len > 0U && (now_ms - p->last_byte_ms) > 15U) {
        p->len = 0U;
    }
    p->last_byte_ms = now_ms;

    if (p->len == 0U && byte != NS_RS485_SOF0) {
        return 0U;
    }
    if (p->len >= NS_RS485_MAX_FRAME_SIZE) {
        parser_resync(p);
    }
    p->buf[p->len++] = byte;

    while (p->len >= 2U) {
        if (p->buf[1] != NS_RS485_SOF1) {
            parser_resync(p);
            continue;
        }
        if (p->len < 3U) {
            return 0U;
        }
        uint8_t ftype = p->buf[2];
        uint8_t expected_len;
        if (ftype == NS_RS485_TYPE_MASTER) {
            expected_len = NS_RS485_MASTER_SIZE;
        } else if (ftype == NS_RS485_TYPE_SLAVE) {
            expected_len = NS_RS485_SLAVE_SIZE;
        } else {
            p->rx_bad_frame++;
            parser_resync(p);
            continue;
        }
        if (p->len < expected_len) {
            return 0U;
        }

        if (ftype == NS_RS485_TYPE_MASTER) {
            ns_rs485_master_msg_t tmp;
            if (ns_rs485_decode_master(p->buf, &tmp)) {
                if (out_master != NULL) {
                    *out_master = tmp;
                }
                p->rx_ok_count++;
                p->len = 0U;
                return NS_RS485_TYPE_MASTER;
            }
        } else {
            ns_rs485_slave_msg_t tmp;
            if (ns_rs485_decode_slave(p->buf, &tmp)) {
                if (out_slave != NULL) {
                    *out_slave = tmp;
                }
                p->rx_ok_count++;
                p->len = 0U;
                return NS_RS485_TYPE_SLAVE;
            }
        }
        p->rx_crc_err++;
        parser_resync(p);
    }
    return 0U;
}

static int16_t crsf_to_stick660(uint16_t raw) {
    int32_t d = (int32_t)raw - 992L;
    int32_t scaled;
    if (d > -36L && d < 36L) {
        return 0;
    }
    scaled = (d * 660L) / 820L;
    if (scaled > 660L)  scaled = 660L;
    if (scaled < -660L) scaled = -660L;
    return (int16_t)scaled;
}

void ns_crsf_decode_gimbal(const uint16_t ch[16],
                           bool rc_fresh,
                           bool armed_ch11,
                           bool hard_estop,
                           bool spin_top_enable,
                           bool *fire_low_seen,
                           ns_crsf_gimbal_cmd_t *out) {
    bool ch10_low;
    bool ch10_mid;
    bool ch10_high;
    bool ch6_mid;
    bool ch6_high;
    bool fire_ok;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->mode = NS_RMODE_SAFE;

    if (!rc_fresh || ch == NULL) {
        if (fire_low_seen != NULL) {
            *fire_low_seen = false;
        }
        return;
    }

    /* Power-on / reconnect low-latch for CH10 shooter switch */
    ch10_low  = (ch[9] < 700U);
    ch10_mid  = (ch[9] >= 700U && ch[9] <= 1300U);
    ch10_high = (ch[9] > 1300U);
    if (ch10_low && fire_low_seen != NULL) {
        *fire_low_seen = true;
    }
    fire_ok = (fire_low_seen == NULL) ? ch10_low : (*fire_low_seen);

    if (!armed_ch11 || hard_estop) {
        return;
    }

    out->gimbal_allow = true;
    out->pitch_stick  = crsf_to_stick660(ch[2]); /* CH3 (idx 2): Pitch stick */
    out->yaw_stick    = crsf_to_stick660(ch[3]); /* CH4 (idx 3): Yaw stick */

    ch6_mid  = (ch[5] >= 700U && ch[5] <= 1300U);
    ch6_high = (ch[5] > 1300U);

    if (ch6_high || ch6_mid) {
        /* CH6 Mid/High: Vision Auto-Aim */
        if (fire_ok && ch10_high) {
            out->mode = NS_RMODE_TRACK_FIRE;   /* Mode 7: Track + Friction + Feeder */
        } else {
            out->mode = NS_RMODE_NORMAL_TRACK; /* Mode 5: Track / Cruise, no fire */
        }
    } else {
        /* CH6 Low: Manual Gimbal */
        if (fire_ok && ch10_high) {
            out->mode = NS_RMODE_MANUAL_FEED;  /* Mode 8: Manual + Friction + Feeder */
        } else if (fire_ok && ch10_mid) {
            out->mode = NS_RMODE_MANUAL_FRIC;  /* Mode 9: Manual + Friction only */
        } else if (spin_top_enable) {
            out->mode = NS_RMODE_SPINTOP;      /* Mode 2: Manual + Spin-Top */
        } else {
            out->mode = NS_RMODE_NORMAL;       /* Mode 1: Manual */
        }
    }
}
