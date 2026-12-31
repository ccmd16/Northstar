#ifndef NORTHSTAR_NS_VEHICLE_H
#define NORTHSTAR_NS_VEHICLE_H

#include "northstar/ns_balance.h"
#include "northstar/ns_friction.h"
#include "northstar/ns_gimbal.h"
#include "northstar/ns_vehicle_status.h"

/* Pure preview. The only chassis input is a read-only snapshot of a completed step. */
typedef struct {
    uint32_t input_timeout_ms;
    uint32_t feedback_timeout_ms;
    uint32_t service_timeout_ms;
    uint32_t max_step_ms;
    ns_gimbal_limits_t gimbal;
    ns_friction_limits_t friction;
} ns_vehicle_profile_t;

typedef struct {
    ns_sample_time_t stamp;
    bool stop;
    bool track_gimbal;
    bool spin_wheels;
    ns_gimbal_angles_t gimbal;
    double wheel_rpm;
} ns_vehicle_request_t;

typedef struct {
    ns_sample_time_t chassis_time;
    ns_sample_time_t gimbal_time;
    ns_sample_time_t friction_time;
    ns_gimbal_angles_t gimbal;
    ns_friction_feedback_t friction;
    ns_referee_sample_t referee;
    ns_power_sample_t power;
    ns_feeder_sample_t feeder;
} ns_vehicle_feedback_t;

enum {
    NS_PREVIEW_CONFIG = 1U << 0,
    NS_PREVIEW_STOP = 1U << 1,
    NS_PREVIEW_INPUT = 1U << 2,
    NS_PREVIEW_CHASSIS = 1U << 3,
    NS_PREVIEW_REFEREE = 1U << 4,
    NS_PREVIEW_POWER = 1U << 5,
    NS_PREVIEW_FEEDBACK = 1U << 6,
    NS_PREVIEW_REARM = 1U << 7,
    NS_PREVIEW_TIMING = 1U << 8,
    NS_PREVIEW_RANGE = 1U << 9
};

typedef struct {
    uint32_t last_ms;
    bool started;
    bool gimbal_armed;
    bool friction_armed;
    ns_gimbal_state_t gimbal;
    ns_friction_state_t friction;
} ns_vehicle_state_t;

typedef struct {
    ns_run_mode_t chassis_mode;
    uint32_t chassis_lock;
    ns_referee_status_t referee;
    ns_power_status_t power;
    ns_feeder_status_t feeder;
    uint32_t gimbal_block;
    uint32_t friction_block;
    bool gimbal_valid;
    bool friction_valid;
    ns_gimbal_angles_t gimbal_reference;
    double friction_reference_rpm;
    bool friction_settled;
} ns_vehicle_preview_t;

extern const ns_vehicle_profile_t ns_vehicle_defaults;
ns_vehicle_preview_t ns_vehicle_preview(ns_vehicle_state_t *state, const ns_vehicle_profile_t *cfg,
                                        const ns_balance_output_t *chassis,
                                        const ns_vehicle_request_t *request,
                                        const ns_vehicle_feedback_t *feedback, uint32_t now_ms);
#endif
