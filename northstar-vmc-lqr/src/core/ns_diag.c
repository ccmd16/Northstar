#include "northstar/ns_diag.h"

#include <string.h>

void ns_diag_init(ns_diag_context_t *ctx, const ns_vehicle_config_t *cfg) {
    uint32_t i;
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    for (i = 0U; i < NS_ACTUATOR_COUNT; ++i) {
        ctx->channels[i].channel = (ns_channel_id_t)i;
        ctx->channels[i].min_dt_us = UINT64_MAX;
    }
    ctx->power_gate = ns_config_evaluate_power_gate(cfg);
}

static void ns_bump_bad_counter(ns_bad_frame_counters_t *bc, ns_parse_status_t st) {
    switch (st) {
        case NS_PARSE_ERR_NULL_ARG:      bc->null_arg += 1U; break;
        case NS_PARSE_ERR_EXTENDED_ID:   bc->extended_id += 1U; break;
        case NS_PARSE_ERR_RTR_FRAME:     bc->rtr_frame += 1U; break;
        case NS_PARSE_ERR_FD_FRAME:      bc->fd_frame += 1U; break;
        case NS_PARSE_ERR_UNKNOWN_ID:    bc->unknown_id += 1U; break;
        case NS_PARSE_ERR_BAD_DLC:       bc->bad_dlc += 1U; break;
        case NS_PARSE_ERR_ID_MISMATCH:   bc->id_mismatch += 1U; break;
        case NS_PARSE_ERR_INVALID_STATE: bc->invalid_state += 1U; break;
        case NS_PARSE_ERR_VALUE_RANGE:   bc->value_range += 1U; break;
        case NS_PARSE_ERR_TEMP_RANGE:    bc->temp_range += 1U; break;
        default: break;
    }
}

ns_parse_status_t ns_diag_ingest_frame(ns_diag_context_t         *ctx,
                                       const ns_vehicle_config_t *cfg,
                                       const ns_can_frame_t      *frame,
                                       ns_parsed_frame_t         *out_parsed) {
    ns_parsed_frame_t local_parsed;
    ns_parsed_frame_t *p = (out_parsed != NULL) ? out_parsed : &local_parsed;
    ns_parse_status_t st;

    if (ctx == NULL || cfg == NULL || frame == NULL) {
        if (ctx != NULL) {
            ctx->total_bad_frames += 1U;
            ctx->bad_counts.null_arg += 1U;
        }
        return NS_PARSE_ERR_NULL_ARG;
    }

    ctx->total_frames_ingested += 1U;
    ctx->power_gate = ns_config_evaluate_power_gate(cfg);

    st = ns_protocol_parse_frame(cfg, frame, p);
    if (st != NS_PARSE_OK) {
        ctx->total_bad_frames += 1U;
        ns_bump_bad_counter(&ctx->bad_counts, st);
        if ((uint32_t)p->channel < NS_ACTUATOR_COUNT) {
            ns_channel_diag_t *cd = &ctx->channels[(uint32_t)p->channel];
            cd->bad_frames += 1U;
            cd->last_parse_status = st;
            cd->live_quality_flags |= NS_QF_RECENT_BAD_FRAME;
            cd->latched_quality_flags |= NS_QF_RECENT_BAD_FRAME;
        }
        return st;
    }

    /* Frame parsed cleanly for a known channel. */
    {
        ns_channel_diag_t *cd = &ctx->channels[(uint32_t)p->channel];
        uint32_t frame_qflags = p->quality_flags;

        if (frame->timestamp_us > ctx->last_bus_rx_ts_us) {
            ctx->last_bus_rx_ts_us = frame->timestamp_us;
        }

        cd->last_parse_status = NS_PARSE_OK;
        cd->last_frame_kind = p->kind;

        if (p->kind == NS_FRAME_DM_PARAM_REPLY || p->kind == NS_FRAME_DM_PARAM_SAVE_ACK) {
            ctx->total_param_frames += 1U;
            cd->param_reply_frames += 1U;
            cd->last_dm_param = p->payload.dm_param;
            return NS_PARSE_OK;
        }

        /* State feedback frame (C620 or Damiao). */
        ctx->total_valid_frames += 1U;

        if (cd->seen_valid_state) {
            if (frame->timestamp_us < cd->last_rx_ts_us) {
                cd->non_monotonic_count += 1U;
                frame_qflags |= NS_QF_NON_MONOTONIC_TIME;
            } else {
                uint64_t dt = frame->timestamp_us - cd->last_rx_ts_us;
                cd->last_dt_us = dt;
                if (dt < cd->min_dt_us) {
                    cd->min_dt_us = dt;
                }
                if (dt > cd->max_dt_us) {
                    cd->max_dt_us = dt;
                }
                cd->last_rx_ts_us = frame->timestamp_us;
            }

            if (memcmp(cd->last_raw_data, frame->data, frame->dlc) == 0) {
                cd->duplicate_payload_streak += 1U;
            } else {
                cd->duplicate_payload_streak = 0U;
            }
        } else {
            cd->first_rx_ts_us = frame->timestamp_us;
            cd->last_rx_ts_us = frame->timestamp_us;
        }

        memcpy(cd->last_raw_data, frame->data, frame->dlc);

        if (p->kind == NS_FRAME_C620_STATE) {
            const ns_c620_feedback_t *fb = &p->payload.c620;
            if (!cd->seen_valid_state) {
                cd->min_rotor_rpm = fb->rotor_rpm;
                cd->max_rotor_rpm = fb->rotor_rpm;
                cd->initial_pos_deg = fb->rotor_angle_deg;
                cd->unwrapped_angle_rad = fb->rotor_angle_rad;
            } else {
                int32_t raw_diff = (int32_t)fb->rotor_raw - (int32_t)cd->last_c620.rotor_raw;
                if (raw_diff > 4096) {
                    cd->wrap_turn_count -= 1;
                } else if (raw_diff < -4096) {
                    cd->wrap_turn_count += 1;
                }
                cd->unwrapped_angle_rad =
                    ((double)cd->wrap_turn_count) * (2.0 * NS_PI) + fb->rotor_angle_rad;
                if (fb->rotor_rpm < cd->min_rotor_rpm) {
                    cd->min_rotor_rpm = fb->rotor_rpm;
                }
                if (fb->rotor_rpm > cd->max_rotor_rpm) {
                    cd->max_rotor_rpm = fb->rotor_rpm;
                }
            }
            cd->last_c620 = *fb;
        } else if (p->kind == NS_FRAME_DM_STATE) {
            const ns_damiao_feedback_t *fb = &p->payload.damiao;
            const ns_actuator_config_t *act = ns_config_get_actuator(cfg, p->channel);
            double span_rad = (act != NULL) ? (2.0 * act->dm_pmax_rad) : 25.0;

            if (!cd->seen_valid_state) {
                cd->initial_pos_deg = fb->position_deg;
                cd->min_delta_deg = 0.0;
                cd->max_delta_deg = 0.0;
                cd->unwrapped_angle_rad = fb->position_rad;
            } else {
                double diff_rad = fb->position_rad - cd->last_damiao.position_rad;
                double delta_deg;
                if (diff_rad > 0.5 * span_rad) {
                    cd->wrap_turn_count -= 1;
                } else if (diff_rad < -0.5 * span_rad) {
                    cd->wrap_turn_count += 1;
                }
                cd->unwrapped_angle_rad =
                    ((double)cd->wrap_turn_count) * span_rad + fb->position_rad;
                delta_deg = (cd->unwrapped_angle_rad * NS_RAD_TO_DEG) - cd->initial_pos_deg;
                if (delta_deg < cd->min_delta_deg) {
                    cd->min_delta_deg = delta_deg;
                }
                if (delta_deg > cd->max_delta_deg) {
                    cd->max_delta_deg = delta_deg;
                }
            }
            cd->last_damiao = *fb;
        }

        cd->seen_valid_state = true;
        cd->valid_state_frames += 1U;
        cd->live_quality_flags = frame_qflags;
        cd->latched_quality_flags |= frame_qflags;
        p->quality_flags = frame_qflags;
    }

    return NS_PARSE_OK;
}

void ns_diag_record_poll_cancel(ns_diag_context_t *ctx,
                                ns_channel_id_t    ch,
                                uint64_t           timestamp_us) {
    (void)timestamp_us;
    if (ctx == NULL || (uint32_t)ch >= NS_ACTUATOR_COUNT) {
        return;
    }
    ctx->total_poll_cancels += 1U;
    ctx->channels[(uint32_t)ch].poll_cancel_count += 1U;
    ctx->channels[(uint32_t)ch].live_quality_flags |= NS_QF_POLL_CANCELLED;
    ctx->channels[(uint32_t)ch].latched_quality_flags |= NS_QF_POLL_CANCELLED;
}

ns_channel_health_t ns_diag_evaluate_channel(const ns_diag_context_t   *ctx,
                                             const ns_vehicle_config_t *cfg,
                                             ns_channel_id_t            ch,
                                             uint64_t                   now_us) {
    ns_channel_health_t h;
    const ns_channel_diag_t *cd;
    const ns_actuator_config_t *act;
    uint64_t fresh_max_us;
    uint64_t warn_max_us;

    memset(&h, 0, sizeof(h));
    h.channel = ch;
    h.timeliness = NS_TIMELINESS_NEVER_SEEN;
    h.quality = NS_QUALITY_UNSEEN;

    if (ctx == NULL || cfg == NULL || (uint32_t)ch >= NS_ACTUATOR_COUNT) {
        return h;
    }

    cd = &ctx->channels[(uint32_t)ch];
    act = &cfg->actuators[(uint32_t)ch];
    h.quality_flags = cd->live_quality_flags;

    if (!cd->seen_valid_state) {
        if (cd->bad_frames > 0U) {
            h.quality = NS_QUALITY_FAULT;
        }
        return h;
    }

    if (now_us >= cd->last_rx_ts_us) {
        h.age_us = now_us - cd->last_rx_ts_us;
    } else {
        h.age_us = 0U;
        h.quality_flags |= NS_QF_NON_MONOTONIC_TIME;
    }
    h.age_ms = ((double)h.age_us) / 1000.0;

    if (act->protocol == NS_PROTO_DJI_C620) {
        fresh_max_us = (uint64_t)cfg->timeliness.wheel_fresh_max_ms * 1000ULL;
        warn_max_us = (uint64_t)cfg->timeliness.wheel_warn_max_ms * 1000ULL;
    } else {
        fresh_max_us = (uint64_t)cfg->timeliness.hip_fresh_max_ms * 1000ULL;
        warn_max_us = (uint64_t)cfg->timeliness.hip_warn_max_ms * 1000ULL;
    }

    if (h.age_us <= fresh_max_us) {
        h.timeliness = NS_TIMELINESS_FRESH;
    } else if (h.age_us <= warn_max_us) {
        h.timeliness = NS_TIMELINESS_WARN;
        h.quality_flags |= NS_QF_AGE_WARN;
    } else {
        h.timeliness = NS_TIMELINESS_STALE;
        h.quality_flags |= NS_QF_AGE_STALE;
    }

    /* Fault precedence: actuator fault / unexpected enable / recent bad frame > stale > degraded > good. */
    if ((h.quality_flags & (NS_QF_ACTUATOR_FAULT | NS_QF_UNEXPECTED_ENABLED |
                            NS_QF_RECENT_BAD_FRAME)) != 0U) {
        h.quality = NS_QUALITY_FAULT;
    } else if (h.timeliness == NS_TIMELINESS_STALE) {
        h.quality = NS_QUALITY_STALE;
    } else if (h.timeliness == NS_TIMELINESS_WARN ||
               (h.quality_flags & (NS_QF_OVERTEMP_WARN | NS_QF_RESERVED_NONZERO |
                                   NS_QF_NON_MONOTONIC_TIME | NS_QF_POLL_CANCELLED)) != 0U) {
        h.quality = NS_QUALITY_DEGRADED;
    } else {
        h.quality = NS_QUALITY_GOOD;
    }

    return h;
}

const char *ns_timeliness_str(ns_timeliness_t t) {
    switch (t) {
        case NS_TIMELINESS_NEVER_SEEN: return "NEVER_SEEN";
        case NS_TIMELINESS_FRESH:      return "FRESH";
        case NS_TIMELINESS_WARN:       return "WARN";
        case NS_TIMELINESS_STALE:      return "STALE";
        default:                       return "UNKNOWN";
    }
}

const char *ns_quality_str(ns_quality_level_t q) {
    switch (q) {
        case NS_QUALITY_UNSEEN:   return "UNSEEN";
        case NS_QUALITY_GOOD:     return "GOOD";
        case NS_QUALITY_DEGRADED: return "DEGRADED";
        case NS_QUALITY_STALE:    return "STALE";
        case NS_QUALITY_FAULT:    return "FAULT";
        default:                  return "UNKNOWN";
    }
}
