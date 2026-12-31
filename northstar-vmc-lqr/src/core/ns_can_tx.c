#include "northstar/ns_can_tx.h"

#include <string.h>

static double ns_clamp_f64(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

uint16_t ns_damiao_float_to_uint(double x, double x_min, double x_max, uint8_t bits) {
    double clamped;
    double span;
    uint32_t max_code;
    double scaled;

    if (bits == 0U || bits > 16U || !(x_max > x_min)) {
        return 0U;
    }
    clamped = ns_clamp_f64(x, x_min, x_max);
    span = x_max - x_min;
    max_code = (1UL << bits) - 1UL;
    scaled = (clamped - x_min) * ((double)max_code) / span;
    if (scaled < 0.0) {
        return 0U;
    }
    if (scaled > (double)max_code) {
        return (uint16_t)max_code;
    }
    return (uint16_t)(scaled + 0.5);
}

int16_t ns_c620_amps_to_raw(double amps, double max_abs_amps) {
    double lim = ns_clamp_f64(max_abs_amps, 0.0, 20.0);
    double clamped = ns_clamp_f64(amps, -lim, lim);
    double raw = clamped * (16384.0 / 20.0);
    if (raw > 16384.0) raw = 16384.0;
    if (raw < -16384.0) raw = -16384.0;
    return (int16_t)(raw >= 0.0 ? (raw + 0.5) : (raw - 0.5));
}

void ns_can_encode_c620_0x200(int16_t curr_id1,
                              int16_t curr_id2,
                              int16_t curr_id3,
                              int16_t curr_id4,
                              ns_can_frame_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->can_id = 0x200U;
    out->dlc = 8U;
    out->data[0] = (uint8_t)((uint16_t)curr_id1 >> 8);
    out->data[1] = (uint8_t)((uint16_t)curr_id1 & 0xFFU);
    out->data[2] = (uint8_t)((uint16_t)curr_id2 >> 8);
    out->data[3] = (uint8_t)((uint16_t)curr_id2 & 0xFFU);
    out->data[4] = (uint8_t)((uint16_t)curr_id3 >> 8);
    out->data[5] = (uint8_t)((uint16_t)curr_id3 & 0xFFU);
    out->data[6] = (uint8_t)((uint16_t)curr_id4 >> 8);
    out->data[7] = (uint8_t)((uint16_t)curr_id4 & 0xFFU);
}

static void ns_encode_dm_special(uint16_t esc_id, uint8_t cmd_byte, ns_can_frame_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->can_id = esc_id & 0x7FFU;
    out->dlc = 8U;
    out->data[0] = 0xFFU;
    out->data[1] = 0xFFU;
    out->data[2] = 0xFFU;
    out->data[3] = 0xFFU;
    out->data[4] = 0xFFU;
    out->data[5] = 0xFFU;
    out->data[6] = 0xFFU;
    out->data[7] = cmd_byte;
}

void ns_can_encode_dm_enable(uint16_t esc_id, ns_can_frame_t *out) {
    ns_encode_dm_special(esc_id, 0xFCU, out);
}

void ns_can_encode_dm_disable(uint16_t esc_id, ns_can_frame_t *out) {
    ns_encode_dm_special(esc_id, 0xFDU, out);
}

void ns_can_encode_dm_clear_faults(uint16_t esc_id, ns_can_frame_t *out) {
    ns_encode_dm_special(esc_id, 0xFBU, out);
}

void ns_can_encode_dm_mit(uint16_t esc_id,
                          double   p_des_rad,
                          double   v_des_rad_s,
                          double   kp,
                          double   kd,
                          double   t_ff_nm,
                          double   pmax_rad,
                          double   vmax_rad_s,
                          double   tmax_nm,
                          ns_can_frame_t *out) {
    uint16_t p_u, v_u, kp_u, kd_u, t_u;
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->can_id = esc_id & 0x7FFU;
    out->dlc = 8U;

    p_u  = ns_damiao_float_to_uint(p_des_rad,   -pmax_rad,   pmax_rad,   16U);
    v_u  = ns_damiao_float_to_uint(v_des_rad_s, -vmax_rad_s, vmax_rad_s, 12U);
    kp_u = ns_damiao_float_to_uint(kp,           0.0,        500.0,      12U);
    kd_u = ns_damiao_float_to_uint(kd,           0.0,        5.0,        12U);
    t_u  = ns_damiao_float_to_uint(t_ff_nm,     -tmax_nm,    tmax_nm,    12U);

    out->data[0] = (uint8_t)(p_u >> 8);
    out->data[1] = (uint8_t)(p_u & 0xFFU);
    out->data[2] = (uint8_t)(v_u >> 4);
    out->data[3] = (uint8_t)(((v_u & 0x0FU) << 4) | (kp_u >> 8));
    out->data[4] = (uint8_t)(kp_u & 0xFFU);
    out->data[5] = (uint8_t)(kd_u >> 4);
    out->data[6] = (uint8_t)(((kd_u & 0x0FU) << 4) | (t_u >> 8));
    out->data[7] = (uint8_t)(t_u & 0xFFU);
}
