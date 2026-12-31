#include "northstar/ns_vehicle.h"

/* A lost permission consumes the request. An explicit inactive sample is required
 * before a new preview. Each subsystem owns its latch. */
static bool requested(bool active, bool *armed, uint32_t *block) {
    if (*block) {
        *armed = false;
        return false;
    }
    if (!active) {
        *armed = true;
        return false;
    }
    if (!*armed)
        *block |= NS_PREVIEW_REARM;
    return *armed;
}

static uint32_t common_block(const ns_vehicle_profile_t *cfg, const ns_balance_output_t *chassis,
                             const ns_vehicle_request_t *request, const ns_vehicle_feedback_t *feedback,
                             const ns_vehicle_preview_t *out, uint32_t now_ms, uint32_t elapsed_ms) {
    uint32_t block = 0;
    if (!cfg->max_step_ms || cfg->max_step_ms >= INT32_MAX || !cfg->input_timeout_ms ||
        cfg->input_timeout_ms >= INT32_MAX || !cfg->feedback_timeout_ms ||
        cfg->feedback_timeout_ms >= INT32_MAX || !cfg->service_timeout_ms ||
        cfg->service_timeout_ms >= INT32_MAX)
        block |= NS_PREVIEW_CONFIG;
    if (request->stop)
        block |= NS_PREVIEW_STOP;
    if (elapsed_ms > cfg->max_step_ms)
        block |= NS_PREVIEW_TIMING;
    if (!ns_sample_fresh(request->stamp, now_ms, cfg->input_timeout_ms))
        block |= NS_PREVIEW_INPUT;
    if (!ns_sample_fresh(feedback->chassis_time, now_ms, cfg->feedback_timeout_ms) ||
        chassis->active_mode != NS_RUN_MODE_BALANCE || chassis->lock_reason_mask ||
        chassis->enabled_mask != 0x0F)
        block |= NS_PREVIEW_CHASSIS;
    if (!out->power.valid || out->power.headroom_w <= 0.0)
        block |= NS_PREVIEW_POWER;
    return block;
}

ns_vehicle_preview_t ns_vehicle_preview(ns_vehicle_state_t *state, const ns_vehicle_profile_t *cfg,
                                        const ns_balance_output_t *chassis,
                                        const ns_vehicle_request_t *request,
                                        const ns_vehicle_feedback_t *feedback, uint32_t now_ms) {
    ns_vehicle_preview_t out = {0};
    if (!state || !cfg || !chassis || !request || !feedback) {
        if (state)
            *state = (ns_vehicle_state_t){0};
        out.gimbal_block = out.friction_block = NS_PREVIEW_INPUT;
        return out;
    }
    const uint32_t elapsed_ms = state->started ? now_ms - state->last_ms : 0U;
    const double dt_s = elapsed_ms * 0.001;
    state->started = true;
    state->last_ms = now_ms;

    out.chassis_mode = chassis->active_mode;
    out.chassis_lock = chassis->lock_reason_mask;
    out.referee = ns_referee_status(feedback->referee, now_ms, cfg->service_timeout_ms);
    out.power = ns_power_status(feedback->power, now_ms, cfg->service_timeout_ms);
    out.feeder = ns_feeder_status(feedback->feeder, now_ms, cfg->feedback_timeout_ms);
    const uint32_t common = common_block(cfg, chassis, request, feedback, &out, now_ms, elapsed_ms);

    out.gimbal_block = common;
    if (!ns_gimbal_limits_valid(&cfg->gimbal))
        out.gimbal_block |= NS_PREVIEW_CONFIG;
    if (!out.referee.gimbal_allowed)
        out.gimbal_block |= NS_PREVIEW_REFEREE;
    if (!ns_sample_fresh(feedback->gimbal_time, now_ms, cfg->feedback_timeout_ms))
        out.gimbal_block |= NS_PREVIEW_FEEDBACK;
    if (requested(request->track_gimbal, &state->gimbal_armed, &out.gimbal_block)) {
        out.gimbal_valid =
            ns_gimbal_preview(&state->gimbal, &cfg->gimbal, feedback->gimbal, request->gimbal, dt_s);
        if (!out.gimbal_valid) {
            out.gimbal_block |= NS_PREVIEW_RANGE;
            state->gimbal_armed = false;
        }
    } else {
        state->gimbal = (ns_gimbal_state_t){0};
    }
    out.gimbal_reference = state->gimbal.reference;

    out.friction_block = common;
    if (!ns_friction_limits_valid(&cfg->friction))
        out.friction_block |= NS_PREVIEW_CONFIG;
    if (!out.referee.friction_allowed)
        out.friction_block |= NS_PREVIEW_REFEREE;
    if (!ns_sample_fresh(feedback->friction_time, now_ms, cfg->feedback_timeout_ms))
        out.friction_block |= NS_PREVIEW_FEEDBACK;
    if (requested(request->spin_wheels, &state->friction_armed, &out.friction_block)) {
        out.friction_valid = ns_friction_preview(&state->friction, &cfg->friction, feedback->friction,
                                                 request->wheel_rpm, now_ms, dt_s);
        if (!out.friction_valid) {
            out.friction_block |= NS_PREVIEW_RANGE;
            state->friction_armed = false;
        }
    } else {
        state->friction = (ns_friction_state_t){0};
    }
    out.friction_reference_rpm = state->friction.reference_rpm;
    out.friction_settled = state->friction.settled;
    return out;
}
