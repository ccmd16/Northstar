#ifndef NORTHSTAR_NS_GIMBAL_H
#define NORTHSTAR_NS_GIMBAL_H
#include <stdbool.h>

/* Radians in a calibrated, unwrapped joint frame. No assumption about a slip ring. */
typedef struct {
    double yaw_rad;
    double pitch_rad;
} ns_gimbal_angles_t;

typedef struct {
    double min_rad;
    double max_rad;
    double max_rate_rad_s;
} ns_axis_range_t;

typedef struct {
    ns_axis_range_t yaw;
    ns_axis_range_t pitch;
} ns_gimbal_limits_t;

typedef struct {
    bool tracking;
    ns_gimbal_angles_t reference;
} ns_gimbal_state_t;

bool ns_gimbal_limits_valid(const ns_gimbal_limits_t *limits);
bool ns_gimbal_preview(ns_gimbal_state_t *state, const ns_gimbal_limits_t *limits,
                       ns_gimbal_angles_t measured, ns_gimbal_angles_t requested, double dt_s);
#endif
