#ifndef NORTHSTAR_NS_FRICTION_H
#define NORTHSTAR_NS_FRICTION_H
#include <stdbool.h>
#include <stdint.h>

/* Use positive wheel rpm after normalizing each encoder's direction. */
typedef struct {
    double left_rpm;
    double right_rpm;
} ns_friction_feedback_t;

typedef struct {
    double max_rpm;
    double rate_rpm_s;
    double tolerance_rpm;
    uint32_t dwell_ms;
} ns_friction_limits_t;

typedef struct {
    double reference_rpm;
    double previous_target_rpm;
    uint32_t in_band_since_ms;
    bool in_band;
    bool settled;
} ns_friction_state_t;

bool ns_friction_limits_valid(const ns_friction_limits_t *limits);
bool ns_friction_preview(ns_friction_state_t *state, const ns_friction_limits_t *limits,
                         ns_friction_feedback_t measured, double target_rpm, uint32_t now_ms, double dt_s);
#endif
