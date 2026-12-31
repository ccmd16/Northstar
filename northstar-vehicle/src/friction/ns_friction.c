#include "northstar/ns_friction.h"

#include <math.h>

bool ns_friction_limits_valid(const ns_friction_limits_t *limits) {
    return limits && isfinite(limits->max_rpm) && limits->max_rpm > 0.0 && isfinite(limits->rate_rpm_s) &&
           limits->rate_rpm_s > 0.0 && isfinite(limits->tolerance_rpm) && limits->tolerance_rpm > 0.0 &&
           limits->tolerance_rpm < limits->max_rpm && limits->dwell_ms > 0 && limits->dwell_ms < INT32_MAX;
}

static bool valid_rpm(double rpm, const ns_friction_limits_t *limits) {
    return rpm >= 0.0 && rpm <= limits->max_rpm;
}

bool ns_friction_preview(ns_friction_state_t *state, const ns_friction_limits_t *limits,
                         ns_friction_feedback_t measured, double target_rpm, uint32_t now_ms, double dt_s) {
    if (!state)
        return false;
    if (!ns_friction_limits_valid(limits) || !isfinite(dt_s) || dt_s < 0.0 ||
        !valid_rpm(measured.left_rpm, limits) || !valid_rpm(measured.right_rpm, limits) ||
        !valid_rpm(target_rpm, limits) || !valid_rpm(state->reference_rpm, limits)) {
        *state = (ns_friction_state_t){0};
        return false;
    }

    const double step = limits->rate_rpm_s * dt_s;
    if (state->reference_rpm < target_rpm)
        state->reference_rpm = fmin(target_rpm, state->reference_rpm + step);
    else
        state->reference_rpm = fmax(target_rpm, state->reference_rpm - step);

    /* A dwell belongs to a single setpoint. Neither a ramp nor idle qualifies. */
    const double tol = limits->tolerance_rpm;
    const bool close = target_rpm > tol && state->reference_rpm == target_rpm &&
                       fabs(measured.left_rpm - target_rpm) <= tol &&
                       fabs(measured.right_rpm - target_rpm) <= tol;
    if (!state->in_band || state->previous_target_rpm != target_rpm)
        state->in_band_since_ms = now_ms;
    state->previous_target_rpm = target_rpm;
    state->in_band = close;
    state->settled = close && (uint32_t)(now_ms - state->in_band_since_ms) >= limits->dwell_ms;
    return true;
}
