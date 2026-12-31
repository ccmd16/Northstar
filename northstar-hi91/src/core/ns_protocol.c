#include "northstar/ns_protocol.h"

#include <string.h>

double ns_damiao_uint_to_double(uint32_t x_int, double x_min, double x_max, uint8_t bits) {
    uint32_t max_code;
    double span;
    if (bits == 0U || bits > 24U) {
        return 0.0;
    }
    max_code = (1UL << bits) - 1UL;
    span = x_max - x_min;
    return ((double)x_int) * span / ((double)max_code) + x_min;
}

double ns_wrap_rad_pi(double angle_rad) {
    const double two_pi = 2.0 * NS_PI;
    while (angle_rad >= NS_PI) {
        angle_rad -= two_pi;
    }
    while (angle_rad < -NS_PI) {
        angle_rad += two_pi;
    }
    return angle_rad;
}

void ns_preview_candidate_hip_angle(double raw_position_rad,
                                    double candidate_zero_320_rad,
                                    int8_t candidate_fb_sign,
                                    double urdf_a320_ref_deg,
                                    double *out_sw_rel_320_deg,
                                    double *out_implied_urdf_deg) {
    double wrapped_delta = ns_wrap_rad_pi(raw_position_rad - candidate_zero_320_rad);
    double sw_deg = ((double)candidate_fb_sign) * wrapped_delta * NS_RAD_TO_DEG;
    if (out_sw_rel_320_deg != NULL) {
        *out_sw_rel_320_deg = sw_deg;
    }
    if (out_implied_urdf_deg != NULL) {
        *out_implied_urdf_deg = urdf_a320_ref_deg + sw_deg;
    }
}

bool ns_damiao_is_valid_state_code(uint8_t state_code) {
    switch (state_code) {
        case NS_DM_STATE_DISABLED:
        case NS_DM_STATE_ENABLED:
        case NS_DM_ERR_OUTPUT_SHAFT_CALIB:
        case NS_DM_ERR_SENSOR_OUTPUT:
        case NS_DM_ERR_MOTOR_ENCODER_CALIB:
        case NS_DM_ERR_OVERVOLTAGE:
        case NS_DM_ERR_UNDERVOLTAGE:
        case NS_DM_ERR_OVERCURRENT:
        case NS_DM_ERR_MOS_OVERTEMP:
        case NS_DM_ERR_COIL_OVERTEMP:
        case NS_DM_ERR_COMM_LOST:
        case NS_DM_ERR_OVERLOAD:
            return true;
        default:
            return false;
    }
}

bool ns_damiao_is_fault_state_code(uint8_t state_code) {
    return (state_code >= NS_DM_ERR_OUTPUT_SHAFT_CALIB);
}

/* Damiao J8009-2EC V1.1 Register Map (Section "Register Map", pp. 20-21). */
bool ns_damiao_is_known_rid(uint8_t rid, bool *out_is_float) {
    bool is_float = false;
    bool known = false;

    if (rid <= 0x24U) {
        known = true;
        switch (rid) {
            case 0x07U: /* MST_ID */
            case 0x08U: /* ESC_ID */
            case 0x09U: /* TIMEOUT */
            case 0x0AU: /* CTRL_MODE */
            case 0x0DU: /* hw_ver */
            case 0x0EU: /* sw_ver */
            case 0x0FU: /* SN */
            case 0x10U: /* NPP */
            case 0x23U: /* can_br */
            case 0x24U: /* sub_ver */
                is_float = false;
                break;
            default:
                is_float = true;
                break;
        }
    } else if ((rid >= 0x32U && rid <= 0x37U) || rid == 0x50U || rid == 0x51U) {
        known = true;
        is_float = true;
    }

    if (out_is_float != NULL) {
        *out_is_float = is_float;
    }
    return known;
}

static bool ns_decode_temp_byte(uint8_t raw_byte,
                                int16_t min_valid_c,
                                int16_t max_valid_c,
                                int16_t *out_temp_c) {
    int16_t val;
    if (raw_byte <= (uint8_t)max_valid_c) {
        val = (int16_t)raw_byte;
    } else if (raw_byte >= 0xD8U) {
        /* Two's-complement negative Celsius down to -40 C (0xD8). */
        val = (int16_t)((int8_t)raw_byte);
    } else {
        return false;
    }

    if (val < min_valid_c || val > max_valid_c) {
        return false;
    }
    *out_temp_c = val;
    return true;
}

static ns_parse_status_t ns_parse_c620(const ns_actuator_config_t *act,
                                       const ns_can_frame_t       *frame,
                                       ns_parsed_frame_t          *out) {
    uint16_t rotor_raw;
    int16_t rotor_rpm;
    int16_t raw_current;
    int16_t temp_c = 0;
    ns_c620_feedback_t *fb = &out->payload.c620;

    if (frame->dlc != 8U) {
        return NS_PARSE_ERR_BAD_DLC;
    }

    rotor_raw = (uint16_t)(((uint16_t)frame->data[0] << 8) | (uint16_t)frame->data[1]);
    if (rotor_raw > 8191U) {
        return NS_PARSE_ERR_VALUE_RANGE;
    }

    rotor_rpm = (int16_t)(((uint16_t)frame->data[2] << 8) | (uint16_t)frame->data[3]);
    raw_current = (int16_t)(((uint16_t)frame->data[4] << 8) | (uint16_t)frame->data[5]);
    if (raw_current < -16384 || raw_current > 16384) {
        return NS_PARSE_ERR_VALUE_RANGE;
    }

    if (!ns_decode_temp_byte(frame->data[6], -40, 185, &temp_c)) {
        return NS_PARSE_ERR_TEMP_RANGE;
    }

    if (temp_c >= 125) {
        out->quality_flags |= NS_QF_OVERTEMP_WARN;
    }
    if (frame->data[7] != 0U) {
        out->quality_flags |= NS_QF_RESERVED_NONZERO;
    }

    fb->rotor_raw = rotor_raw;
    fb->rotor_rpm = rotor_rpm;
    fb->raw_current = raw_current;
    fb->temperature_c = temp_c;
    fb->reserved_byte7 = frame->data[7];
    fb->rotor_angle_rad = ((double)rotor_raw) * (2.0 * NS_PI / 8192.0);
    fb->rotor_angle_deg = ((double)rotor_raw) * (360.0 / 8192.0);
    fb->rotor_omega_rad_s = ((double)rotor_rpm) * (2.0 * NS_PI / 60.0);
    fb->torque_current_a = ((double)raw_current) * (20.0 / 16384.0);
    fb->manual_forward_rotor_rpm =
        ((double)act->observed_manual_forward_sign) * ((double)rotor_rpm);

    if (act->kinematic_scale.has_value && act->output_polarity.has_value &&
        act->kinematic_scale.value != 0.0) {
        fb->calibrated_wheel_rad_s.has_value = true;
        fb->calibrated_wheel_rad_s.value =
            ((double)act->output_polarity.value) * fb->rotor_omega_rad_s *
            act->kinematic_scale.value;
    } else {
        fb->calibrated_wheel_rad_s.has_value = false;
        fb->calibrated_wheel_rad_s.value = 0.0;
    }

    out->kind = NS_FRAME_C620_STATE;
    return NS_PARSE_OK;
}

static ns_parse_status_t ns_parse_damiao(const ns_vehicle_config_t  *cfg,
                                         const ns_actuator_config_t *act,
                                         const ns_can_frame_t       *frame,
                                         ns_parsed_frame_t          *out) {
    uint16_t param_esc_id;
    bool is_float_reg = false;

    /* 1. Damiao Save Parameters ACK: DLC=4, D[0..1]=ESC_ID, D[2]=0xAA, D[3]=0x01 */
    if (frame->dlc == 4U && frame->data[2] == 0xAAU && frame->data[3] == 0x01U) {
        param_esc_id = (uint16_t)(((uint16_t)frame->data[1] << 8) | (uint16_t)frame->data[0]);
        if (param_esc_id != act->setting_id) {
            return NS_PARSE_ERR_ID_MISMATCH;
        }
        out->kind = NS_FRAME_DM_PARAM_SAVE_ACK;
        out->payload.dm_param.esc_id = param_esc_id;
        out->payload.dm_param.op_code = 0xAAU;
        out->payload.dm_param.rid = 0x01U;
        out->payload.dm_param.value_u32 = 0U;
        out->payload.dm_param.value_f32 = 0.0f;
        out->payload.dm_param.is_float_reg = false;
        return NS_PARSE_OK;
    }

    if (frame->dlc != 8U) {
        return NS_PARSE_ERR_BAD_DLC;
    }

    /*
     * 2. Damiao Parameter Read (0x33) / Write (0x55) Reply on MST_ID:
     *    D[0..1] = ESC_ID (0x0003..0x0006 -> D[1] == 0x00), D[2] = 0x33/0x55, D[3] = RID.
     *    In cyclic state feedback, D[1] == 0x00 would imply POS_RAW <= 0x00FF (-12.40 rad),
     *    outside physical single-turn power-on range [-pi, pi] and beyond +/-2*pi.
     */
    if (frame->data[1] == 0x00U &&
        (frame->data[2] == 0x33U || frame->data[2] == 0x55U) &&
        ns_damiao_is_known_rid(frame->data[3], &is_float_reg)) {
        uint32_t raw_u32;
        float raw_f32 = 0.0f;

        param_esc_id = (uint16_t)(((uint16_t)frame->data[1] << 8) | (uint16_t)frame->data[0]);
        if (param_esc_id != act->setting_id) {
            return NS_PARSE_ERR_ID_MISMATCH;
        }
        raw_u32 = ((uint32_t)frame->data[4]) |
                  ((uint32_t)frame->data[5] << 8) |
                  ((uint32_t)frame->data[6] << 16) |
                  ((uint32_t)frame->data[7] << 24);
        memcpy(&raw_f32, &raw_u32, sizeof(raw_f32));

        out->kind = NS_FRAME_DM_PARAM_REPLY;
        out->payload.dm_param.esc_id = param_esc_id;
        out->payload.dm_param.op_code = frame->data[2];
        out->payload.dm_param.rid = frame->data[3];
        out->payload.dm_param.value_u32 = raw_u32;
        out->payload.dm_param.value_f32 = raw_f32;
        out->payload.dm_param.is_float_reg = is_float_reg;
        return NS_PARSE_OK;
    }

    /* 3. Standard Damiao 8-byte cyclic motor state feedback frame. */
    {
        uint8_t controller_id = (uint8_t)(frame->data[0] & 0x0FU);
        uint8_t state_code = (uint8_t)((frame->data[0] >> 4) & 0x0FU);
        uint16_t pos_raw;
        uint16_t vel_raw;
        uint16_t torq_raw;
        int16_t mos_c = 0;
        int16_t rotor_c = 0;
        ns_damiao_feedback_t *fb = &out->payload.damiao;

        if (controller_id != (uint8_t)(act->setting_id & 0x0FU)) {
            return NS_PARSE_ERR_ID_MISMATCH;
        }
        if (!ns_damiao_is_valid_state_code(state_code)) {
            return NS_PARSE_ERR_INVALID_STATE;
        }
        if (!ns_decode_temp_byte(frame->data[6], -40, 150, &mos_c) ||
            !ns_decode_temp_byte(frame->data[7], -40, 150, &rotor_c)) {
            return NS_PARSE_ERR_TEMP_RANGE;
        }

        pos_raw = (uint16_t)(((uint16_t)frame->data[1] << 8) | (uint16_t)frame->data[2]);
        vel_raw = (uint16_t)(((uint16_t)frame->data[3] << 4) | ((uint16_t)frame->data[4] >> 4));
        torq_raw = (uint16_t)((((uint16_t)frame->data[4] & 0x0FU) << 8) | (uint16_t)frame->data[5]);

        if (ns_damiao_is_fault_state_code(state_code)) {
            out->quality_flags |= NS_QF_ACTUATOR_FAULT;
        } else if (state_code == NS_DM_STATE_ENABLED && cfg->timeliness.passive_listen_stage) {
            out->quality_flags |= NS_QF_UNEXPECTED_ENABLED;
        }
        if (mos_c >= 100 || rotor_c >= 100) {
            out->quality_flags |= NS_QF_OVERTEMP_WARN;
        }

        fb->controller_id = controller_id;
        fb->state_code = state_code;
        fb->position_raw = pos_raw;
        fb->velocity_raw = vel_raw;
        fb->torque_raw = torq_raw;
        fb->mos_temp_c = mos_c;
        fb->rotor_temp_c = rotor_c;

        fb->position_rad =
            ns_damiao_uint_to_double(pos_raw, -act->dm_pmax_rad, act->dm_pmax_rad, 16U);
        fb->position_deg = fb->position_rad * NS_RAD_TO_DEG;
        fb->velocity_rad_s =
            ns_damiao_uint_to_double(vel_raw, -act->dm_vmax_rad_s, act->dm_vmax_rad_s, 12U);
        fb->torque_nm =
            ns_damiao_uint_to_double(torq_raw, -act->dm_tmax_nm, act->dm_tmax_nm, 12U);
        fb->manual_forward_vel_rad_s =
            ((double)act->observed_manual_forward_sign) * fb->velocity_rad_s;

        if (act->encoder_mechanical_zero_rad.has_value &&
            act->kinematic_scale.has_value &&
            act->kinematic_scale.value != 0.0) {
            fb->calibrated_joint_rad.has_value = true;
            fb->calibrated_joint_rad.value =
                (fb->position_rad - act->encoder_mechanical_zero_rad.value) *
                act->kinematic_scale.value;
        } else {
            fb->calibrated_joint_rad.has_value = false;
            fb->calibrated_joint_rad.value = 0.0;
        }

        out->kind = NS_FRAME_DM_STATE;
        return NS_PARSE_OK;
    }
}

ns_parse_status_t ns_protocol_parse_frame(const ns_vehicle_config_t *cfg,
                                          const ns_can_frame_t      *frame,
                                          ns_parsed_frame_t         *out) {
    const ns_actuator_config_t *act;
    ns_parse_status_t st;

    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->channel = NS_CH_UNKNOWN;
    }
    if (cfg == NULL || frame == NULL || out == NULL) {
        return NS_PARSE_ERR_NULL_ARG;
    }

    out->can_id = frame->can_id;
    out->timestamp_us = frame->timestamp_us;

    if (frame->is_extended || frame->can_id > 0x7FFU) {
        out->status = NS_PARSE_ERR_EXTENDED_ID;
        return out->status;
    }
    if (frame->is_rtr) {
        out->status = NS_PARSE_ERR_RTR_FRAME;
        return out->status;
    }
    if (frame->is_fd) {
        out->status = NS_PARSE_ERR_FD_FRAME;
        return out->status;
    }
    if (frame->dlc > NS_CAN_MAX_DLC) {
        out->status = NS_PARSE_ERR_BAD_DLC;
        return out->status;
    }

    act = ns_config_find_by_feedback_id(cfg, frame->can_id);
    if (act == NULL) {
        out->status = NS_PARSE_ERR_UNKNOWN_ID;
        return out->status;
    }

    out->channel = act->channel;
    if (act->protocol == NS_PROTO_DJI_C620) {
        st = ns_parse_c620(act, frame, out);
    } else if (act->protocol == NS_PROTO_DAMIAO_MIT) {
        st = ns_parse_damiao(cfg, act, frame, out);
    } else {
        st = NS_PARSE_ERR_UNKNOWN_ID;
    }

    out->status = st;
    return st;
}

const char *ns_parse_status_str(ns_parse_status_t status) {
    switch (status) {
        case NS_PARSE_OK:                return "OK";
        case NS_PARSE_ERR_NULL_ARG:      return "ERR_NULL_ARG";
        case NS_PARSE_ERR_EXTENDED_ID:   return "ERR_EXTENDED_ID";
        case NS_PARSE_ERR_RTR_FRAME:     return "ERR_RTR_FRAME";
        case NS_PARSE_ERR_FD_FRAME:      return "ERR_FD_FRAME";
        case NS_PARSE_ERR_UNKNOWN_ID:    return "ERR_UNKNOWN_ID";
        case NS_PARSE_ERR_BAD_DLC:       return "ERR_BAD_DLC";
        case NS_PARSE_ERR_ID_MISMATCH:   return "ERR_ID_MISMATCH";
        case NS_PARSE_ERR_INVALID_STATE: return "ERR_INVALID_STATE";
        case NS_PARSE_ERR_VALUE_RANGE:   return "ERR_VALUE_RANGE";
        case NS_PARSE_ERR_TEMP_RANGE:    return "ERR_TEMP_RANGE";
        default:                         return "ERR_UNCLASSIFIED";
    }
}

const char *ns_damiao_state_str(uint8_t state_code) {
    switch (state_code) {
        case NS_DM_STATE_DISABLED:          return "DISABLED";
        case NS_DM_STATE_ENABLED:           return "ENABLED";
        case NS_DM_ERR_OUTPUT_SHAFT_CALIB:  return "ERR_OUTPUT_SHAFT_CALIB";
        case NS_DM_ERR_SENSOR_OUTPUT:       return "ERR_SENSOR_OUTPUT";
        case NS_DM_ERR_MOTOR_ENCODER_CALIB: return "ERR_MOTOR_ENCODER_CALIB";
        case NS_DM_ERR_OVERVOLTAGE:         return "ERR_OVERVOLTAGE";
        case NS_DM_ERR_UNDERVOLTAGE:        return "ERR_UNDERVOLTAGE";
        case NS_DM_ERR_OVERCURRENT:         return "ERR_OVERCURRENT";
        case NS_DM_ERR_MOS_OVERTEMP:        return "ERR_MOS_OVERTEMP";
        case NS_DM_ERR_COIL_OVERTEMP:       return "ERR_COIL_OVERTEMP";
        case NS_DM_ERR_COMM_LOST:           return "ERR_COMM_LOST";
        case NS_DM_ERR_OVERLOAD:            return "ERR_OVERLOAD";
        default:                            return "ERR_UNKNOWN_CODE";
    }
}

const char *ns_channel_name(ns_channel_id_t ch) {
    switch (ch) {
        case NS_CH_W1: return "W1";
        case NS_CH_W2: return "W2";
        case NS_CH_J3: return "J3";
        case NS_CH_J4: return "J4";
        case NS_CH_J5: return "J5";
        case NS_CH_J6: return "J6";
        default:       return "UNKNOWN";
    }
}
