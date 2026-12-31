#include "northstar/ns_gimbal.h"

#include <math.h>

static bool valid_axis(ns_axis_range_t axis) {
    return isfinite(axis.min_rad) && isfinite(axis.max_rad) && axis.min_rad < axis.max_rad &&
           isfinite(axis.max_rate_rad_s) && axis.max_rate_rad_s > 0.0;
}

bool ns_gimbal_limits_valid(const ns_gimbal_limits_t *limits) {
    return limits && valid_axis(limits->yaw) && valid_axis(limits->pitch);
}

static bool in_range(double measured, ns_axis_range_t axis) {
    return measured >= axis.min_rad && measured <= axis.max_rad;
}

static double advance(double previous, double requested, ns_axis_range_t axis, double dt_s) {
    const double step = axis.max_rate_rad_s * dt_s;
    const double goal = fmin(axis.max_rad, fmax(axis.min_rad, requested));
    return previous < goal ? fmin(previous + step, goal) : fmax(previous - step, goal);
}

bool ns_gimbal_preview(ns_gimbal_state_t *state, const ns_gimbal_limits_t *limits,
                       ns_gimbal_angles_t measured, ns_gimbal_angles_t requested, double dt_s) {
    if (!state)
        return false;
    if (!ns_gimbal_limits_valid(limits) || !isfinite(dt_s) || dt_s < 0.0 ||
        !in_range(measured.yaw_rad, limits->yaw) || !in_range(measured.pitch_rad, limits->pitch) ||
        !isfinite(requested.yaw_rad) || !isfinite(requested.pitch_rad)) {
        *state = (ns_gimbal_state_t){0};
        return false;
    }

    /* Capture both measured axes before applying even the first slew increment. */
    ns_gimbal_angles_t *ref = &state->reference;
    if (!state->tracking || !in_range(ref->yaw_rad, limits->yaw) ||
        !in_range(ref->pitch_rad, limits->pitch)) {
        *ref = measured;
        state->tracking = true;
    } else {
        ref->yaw_rad = advance(ref->yaw_rad, requested.yaw_rad, limits->yaw, dt_s);
        ref->pitch_rad = advance(ref->pitch_rad, requested.pitch_rad, limits->pitch, dt_s);
    }
    return true;
}
