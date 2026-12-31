#ifndef NORTHSTAR_NS_CONFIG_H_
#define NORTHSTAR_NS_CONFIG_H_

#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    ns_channel_id_t      channel;
    const char          *name;
    const char          *placement;
    const char          *driver_model;
    ns_protocol_kind_t   protocol;
    uint16_t             setting_id;
    uint16_t             feedback_id;
    int8_t               observed_manual_forward_sign; /* -1 or +1 (measured) */

    /* Damiao linear mapping full-scale parameters (NOT safety limits). */
    double               dm_pmax_rad;
    double               dm_vmax_rad_s;
    double               dm_tmax_nm;

    /* Candidate URDF reference tag (NULL if unmapped / wheel). */
    const char          *candidate_urdf_axis;

    /* Stage 07-09 uncalibrated fields: MUST remain has_value == false (null). */
    ns_optional_i32_t    output_polarity;
    ns_optional_f64_t    encoder_mechanical_zero_rad;
    ns_optional_f64_t    kinematic_scale;
    ns_optional_bounds_t travel_bounds_rad;
} ns_actuator_config_t;

typedef struct {
    uint32_t wheel_fresh_max_ms;
    uint32_t wheel_warn_max_ms;
    uint32_t hip_fresh_max_ms;
    uint32_t hip_warn_max_ms;
    bool     passive_listen_stage;
} ns_timeliness_policy_t;

typedef struct {
    uint32_t               schema_version;
    const char            *baseline_commit;
    const char            *stage_name;
    uint32_t               can_bitrate_bps;

    /* Board / chassis / remote fields: unverified items remain null. */
    bool                   has_body_axis_mapping;
    bool                   has_body_imu_bias;
    ns_optional_f64_t      wheel_gear_ratio_measured;
    ns_optional_f64_t      loaded_wheel_radius_m;
    ns_optional_f64_t      match_ready_mass_kg;
    bool                   has_installed_gas_spring_curve;
    bool                   remote_signal_verified;
    bool                   remote_failsafe_verified;
    bool                   external_actuator_power_cut_verified;

    ns_timeliness_policy_t timeliness;
    ns_actuator_config_t   actuators[NS_ACTUATOR_COUNT];
} ns_vehicle_config_t;

/* Blocking reason bitmask for power-mode interlock gate. */
enum {
    NS_GATE_OK                          = 0U,
    NS_GATE_BLOCK_MISSING_OUTPUT_POL    = (1U << 0),
    NS_GATE_BLOCK_MISSING_MECH_ZERO     = (1U << 1),
    NS_GATE_BLOCK_MISSING_KIN_SCALE     = (1U << 2),
    NS_GATE_BLOCK_MISSING_TRAVEL_BOUNDS = (1U << 3),
    NS_GATE_BLOCK_MISSING_WHEEL_RATIO   = (1U << 4),
    NS_GATE_BLOCK_MISSING_IMU_CALIB     = (1U << 5),
    NS_GATE_BLOCK_MISSING_REMOTE_VERIFY = (1U << 6),
    NS_GATE_BLOCK_MISSING_EXT_POWER_CUT = (1U << 7),
    NS_GATE_BLOCK_PASSIVE_STAGE_LOCK    = (1U << 8)
};

typedef struct {
    bool     allow_power_output;
    uint32_t block_mask;
    uint32_t uncalibrated_actuator_count;
} ns_power_gate_result_t;

/* Populate the Stage 07 Northstar baseline configuration (all unknowns null). */
void ns_config_init_stage07_baseline(ns_vehicle_config_t *cfg);

/* Switch hip freshness thresholds between 1 kHz active loop and passive poll replay. */
void ns_config_set_hip_poll_mode(ns_vehicle_config_t *cfg, bool passive_poll_window);

/* Look up actuator config by channel enum or CAN feedback ID. */
const ns_actuator_config_t *ns_config_get_actuator(const ns_vehicle_config_t *cfg,
                                                   ns_channel_id_t ch);
const ns_actuator_config_t *ns_config_find_by_feedback_id(const ns_vehicle_config_t *cfg,
                                                          uint32_t can_id);

/* Evaluate whether the firmware may ever leave silent/passive mode. */
ns_power_gate_result_t ns_config_evaluate_power_gate(const ns_vehicle_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_CONFIG_H_ */
