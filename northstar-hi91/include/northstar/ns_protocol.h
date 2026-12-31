#ifndef NORTHSTAR_NS_PROTOCOL_H_
#define NORTHSTAR_NS_PROTOCOL_H_

#include "northstar/ns_config.h"
#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Decoded DJI C620 feedback payload (0x201, 0x202). */
typedef struct {
    uint16_t          rotor_raw;                 /* 0..8191 */
    int16_t           rotor_rpm;                 /* Rotor speed in rpm */
    int16_t           raw_current;               /* -16384..+16384 -> -20A..+20A */
    int16_t           temperature_c;             /* Motor temperature in C (-40..185) */
    uint8_t           reserved_byte7;            /* DATA[7] (nominal 0x00) */
    double            rotor_angle_rad;           /* [0, 2*pi) */
    double            rotor_angle_deg;           /* [0, 360) */
    double            rotor_omega_rad_s;         /* Rotor angular speed rad/s */
    double            torque_current_a;          /* Converted current in A */
    double            manual_forward_rotor_rpm;  /* Signed by observed manual forward sign */
    ns_optional_f64_t calibrated_wheel_rad_s;    /* Null until kinematic_scale calibrated */
} ns_c620_feedback_t;

/* Decoded Damiao J8009-2EC cyclic state feedback payload (0x013..0x016). */
typedef struct {
    uint8_t           controller_id;             /* D[0] & 0x0F */
    uint8_t           state_code;                /* (D[0] >> 4) & 0x0F */
    uint16_t          position_raw;              /* 16-bit linear mapping */
    uint16_t          velocity_raw;              /* 12-bit linear mapping */
    uint16_t          torque_raw;                /* 12-bit linear mapping */
    int16_t           mos_temp_c;                /* Driver MOSFET temperature C (-40..150) */
    int16_t           rotor_temp_c;              /* Motor coil temperature C (-40..150) */
    double            position_rad;              /* Output shaft position in [-PMAX, +PMAX] */
    double            position_deg;              /* Output shaft position in deg */
    double            velocity_rad_s;            /* Output shaft velocity in [-VMAX, +VMAX] */
    double            torque_nm;                 /* Output shaft torque in [-TMAX, +TMAX] */
    double            manual_forward_vel_rad_s;  /* Signed by observed manual forward sign */
    ns_optional_f64_t calibrated_joint_rad;      /* Null until zero & scale calibrated */
} ns_damiao_feedback_t;

/* Decoded Damiao parameter read/write/save reply on MST_ID (0x013..0x016). */
typedef struct {
    uint16_t esc_id;      /* Little-endian D[0..1] */
    uint8_t  op_code;     /* 0x33=read, 0x55=write, 0xAA=save */
    uint8_t  rid;         /* Register ID (or 0x01 for save ACK) */
    uint32_t value_u32;   /* Raw 32-bit little-endian register payload */
    float    value_f32;   /* IEEE-754 float interpretation of register payload */
    bool     is_float_reg;
} ns_damiao_param_reply_t;

typedef struct {
    ns_parse_status_t status;
    ns_frame_kind_t   kind;
    ns_channel_id_t   channel;
    uint32_t          can_id;
    uint64_t          timestamp_us;
    uint32_t          quality_flags;
    union {
        ns_c620_feedback_t      c620;
        ns_damiao_feedback_t    damiao;
        ns_damiao_param_reply_t dm_param;
    } payload;
} ns_parsed_frame_t;

/* Exact Damiao V1.4 / J8009 V1.1 unsigned fixed-point to float linear mapping. */
double ns_damiao_uint_to_double(uint32_t x_int, double x_min, double x_max, uint8_t bits);

/* Wrap angle in radians into [-pi, +pi) for single-turn power-on zero reconciliation. */
double ns_wrap_rad_pi(double angle_rad);

/*
 * Read-only candidate preview: convert raw Damiao angle to software angle relative to
 * A320 coplanar reference and implied URDF link angle, without activating power gate.
 */
void ns_preview_candidate_hip_angle(double raw_position_rad,
                                    double candidate_zero_320_rad,
                                    int8_t candidate_fb_sign,
                                    double urdf_a320_ref_deg,
                                    double *out_sw_rel_320_deg,
                                    double *out_implied_urdf_deg);

/* Check whether a Damiao status nibble or register address is defined by vendor docs. */
bool ns_damiao_is_valid_state_code(uint8_t state_code);
bool ns_damiao_is_fault_state_code(uint8_t state_code);
bool ns_damiao_is_known_rid(uint8_t rid, bool *out_is_float);

/* Parse a single CAN frame strictly read-only against the vehicle baseline config. */
ns_parse_status_t ns_protocol_parse_frame(const ns_vehicle_config_t *cfg,
                                          const ns_can_frame_t      *frame,
                                          ns_parsed_frame_t         *out);

const char *ns_parse_status_str(ns_parse_status_t status);
const char *ns_damiao_state_str(uint8_t state_code);
const char *ns_channel_name(ns_channel_id_t ch);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_PROTOCOL_H_ */
