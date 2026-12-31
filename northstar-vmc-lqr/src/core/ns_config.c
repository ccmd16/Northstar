#include "northstar/ns_config.h"

#include <string.h>

static ns_optional_f64_t ns_null_f64(void) {
    ns_optional_f64_t v;
    v.has_value = false;
    v.value = 0.0;
    return v;
}

static ns_optional_i32_t ns_null_i32(void) {
    ns_optional_i32_t v;
    v.has_value = false;
    v.value = 0;
    return v;
}

static ns_optional_bounds_t ns_null_bounds(void) {
    ns_optional_bounds_t b;
    b.has_value = false;
    b.min_rad = 0.0;
    b.max_rad = 0.0;
    return b;
}

static void ns_init_actuator(ns_actuator_config_t *dst,
                             ns_channel_id_t       ch,
                             const char           *name,
                             const char           *placement,
                             const char           *driver,
                             ns_protocol_kind_t    proto,
                             uint16_t              setting_id,
                             uint16_t              feedback_id,
                             int8_t                manual_forward_sign,
                             double                pmax,
                             double                vmax,
                             double                tmax,
                             const char           *candidate_urdf_axis) {
    memset(dst, 0, sizeof(*dst));
    dst->channel = ch;
    dst->name = name;
    dst->placement = placement;
    dst->driver_model = driver;
    dst->protocol = proto;
    dst->setting_id = setting_id;
    dst->feedback_id = feedback_id;
    dst->observed_manual_forward_sign = manual_forward_sign;
    dst->dm_pmax_rad = pmax;
    dst->dm_vmax_rad_s = vmax;
    dst->dm_tmax_nm = tmax;
    dst->candidate_urdf_axis = candidate_urdf_axis;

    /* Preserve null for all unmeasured Stage 07-09 calibration items. */
    dst->output_polarity = ns_null_i32();
    dst->encoder_mechanical_zero_rad = ns_null_f64();
    dst->kinematic_scale = ns_null_f64();
    dst->travel_bounds_rad = ns_null_bounds();
}

void ns_config_init_stage07_baseline(ns_vehicle_config_t *cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));

    cfg->schema_version = 1U;
    cfg->baseline_commit = "05f30ddd248a271844e396d58f095fdb9ddd017e";
    cfg->stage_name = "07_mechanical_zero";
    cfg->can_bitrate_bps = 1000000U;

    /* Uncalibrated vehicle parameters remain null / false. */
    cfg->has_body_axis_mapping = false;
    cfg->has_body_imu_bias = false;
    cfg->wheel_gear_ratio_measured = ns_null_f64();
    cfg->loaded_wheel_radius_m = ns_null_f64();
    cfg->match_ready_mass_kg = ns_null_f64();
    cfg->has_installed_gas_spring_curve = false;
    cfg->remote_signal_verified = false;
    cfg->remote_failsafe_verified = false;
    cfg->external_actuator_power_cut_verified = false;

    /* Default timeliness windows: 1 kHz C620 wheels, 25 ms active hip loop. */
    cfg->timeliness.wheel_fresh_max_ms = 5U;
    cfg->timeliness.wheel_warn_max_ms = 25U;
    cfg->timeliness.hip_fresh_max_ms = 25U;
    cfg->timeliness.hip_warn_max_ms = 100U;
    cfg->timeliness.passive_listen_stage = true;

    ns_init_actuator(&cfg->actuators[NS_CH_W1], NS_CH_W1, "W1", "左轮",
                     "M3508/C620", NS_PROTO_DJI_C620,
                     1U, 0x201U, -1, 0.0, 0.0, 0.0, NULL);
    ns_init_actuator(&cfg->actuators[NS_CH_W2], NS_CH_W2, "W2", "右轮",
                     "M3508/C620", NS_PROTO_DJI_C620,
                     2U, 0x202U, 1, 0.0, 0.0, 0.0, NULL);
    ns_init_actuator(&cfg->actuators[NS_CH_J3], NS_CH_J3, "J3", "左前",
                     "J8009-2EC 6415/006", NS_PROTO_DAMIAO_MIT,
                     0x003U, 0x013U, -1, 12.5, 45.0, 54.0, "arm117");
    ns_init_actuator(&cfg->actuators[NS_CH_J4], NS_CH_J4, "J4", "左后",
                     "J8009-2EC 7318/009", NS_PROTO_DAMIAO_MIT,
                     0x004U, 0x014U, -1, 12.5, 45.0, 54.0, "arm217");
    ns_init_actuator(&cfg->actuators[NS_CH_J5], NS_CH_J5, "J5", "右前",
                     "J8009-2EC 6415/006", NS_PROTO_DAMIAO_MIT,
                     0x005U, 0x015U, 1, 12.5, 45.0, 54.0, "arm117");
    ns_init_actuator(&cfg->actuators[NS_CH_J6], NS_CH_J6, "J6", "右后",
                     "J8009-2EC 7318/009", NS_PROTO_DAMIAO_MIT,
                     0x006U, 0x016U, 1, 12.5, 45.0, 54.0, "arm217");
}

void ns_config_set_hip_poll_mode(ns_vehicle_config_t *cfg, bool passive_poll_window) {
    if (cfg == NULL) {
        return;
    }
    if (passive_poll_window) {
        cfg->timeliness.hip_fresh_max_ms = 1000U;
        cfg->timeliness.hip_warn_max_ms = 2500U;
    } else {
        cfg->timeliness.hip_fresh_max_ms = 25U;
        cfg->timeliness.hip_warn_max_ms = 100U;
    }
}

const ns_actuator_config_t *ns_config_get_actuator(const ns_vehicle_config_t *cfg,
                                                   ns_channel_id_t            ch) {
    if (cfg == NULL || (uint32_t)ch >= NS_ACTUATOR_COUNT) {
        return NULL;
    }
    return &cfg->actuators[(uint32_t)ch];
}

const ns_actuator_config_t *ns_config_find_by_feedback_id(const ns_vehicle_config_t *cfg,
                                                          uint32_t                   can_id) {
    uint32_t i;
    if (cfg == NULL) {
        return NULL;
    }
    for (i = 0U; i < NS_ACTUATOR_COUNT; ++i) {
        if ((uint32_t)cfg->actuators[i].feedback_id == can_id) {
            return &cfg->actuators[i];
        }
    }
    return NULL;
}

ns_power_gate_result_t ns_config_evaluate_power_gate(const ns_vehicle_config_t *cfg) {
    ns_power_gate_result_t res;
    uint32_t i;

    res.allow_power_output = false;
    res.block_mask = NS_GATE_OK;
    res.uncalibrated_actuator_count = 0U;

    if (cfg == NULL) {
        res.block_mask = 0x1FFU;
        res.uncalibrated_actuator_count = NS_ACTUATOR_COUNT;
        return res;
    }

    if (cfg->timeliness.passive_listen_stage) {
        res.block_mask |= NS_GATE_BLOCK_PASSIVE_STAGE_LOCK;
    }
    if (!cfg->wheel_gear_ratio_measured.has_value || !cfg->loaded_wheel_radius_m.has_value) {
        res.block_mask |= NS_GATE_BLOCK_MISSING_WHEEL_RATIO;
    }
    if (!cfg->has_body_axis_mapping || !cfg->has_body_imu_bias) {
        res.block_mask |= NS_GATE_BLOCK_MISSING_IMU_CALIB;
    }
    if (!cfg->remote_signal_verified || !cfg->remote_failsafe_verified) {
        res.block_mask |= NS_GATE_BLOCK_MISSING_REMOTE_VERIFY;
    }
    if (!cfg->external_actuator_power_cut_verified) {
        res.block_mask |= NS_GATE_BLOCK_MISSING_EXT_POWER_CUT;
    }

    for (i = 0U; i < NS_ACTUATOR_COUNT; ++i) {
        const ns_actuator_config_t *a = &cfg->actuators[i];
        bool act_missing = false;

        if (!a->output_polarity.has_value ||
            (a->output_polarity.value != -1 && a->output_polarity.value != 1)) {
            res.block_mask |= NS_GATE_BLOCK_MISSING_OUTPUT_POL;
            act_missing = true;
        }
        if (!a->kinematic_scale.has_value || a->kinematic_scale.value == 0.0) {
            res.block_mask |= NS_GATE_BLOCK_MISSING_KIN_SCALE;
            act_missing = true;
        }
        if (a->protocol == NS_PROTO_DAMIAO_MIT) {
            if (!a->encoder_mechanical_zero_rad.has_value) {
                res.block_mask |= NS_GATE_BLOCK_MISSING_MECH_ZERO;
                act_missing = true;
            }
            if (!a->travel_bounds_rad.has_value ||
                !(a->travel_bounds_rad.min_rad < a->travel_bounds_rad.max_rad)) {
                res.block_mask |= NS_GATE_BLOCK_MISSING_TRAVEL_BOUNDS;
                act_missing = true;
            }
        }
        if (act_missing) {
            res.uncalibrated_actuator_count += 1U;
        }
    }

    res.allow_power_output = (res.block_mask == NS_GATE_OK);
    return res;
}
