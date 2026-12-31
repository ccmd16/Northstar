#ifndef NORTHSTAR_NS_DIAG_H_
#define NORTHSTAR_NS_DIAG_H_

#include "northstar/ns_config.h"
#include "northstar/ns_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t null_arg;
    uint32_t extended_id;
    uint32_t rtr_frame;
    uint32_t fd_frame;
    uint32_t unknown_id;
    uint32_t bad_dlc;
    uint32_t id_mismatch;
    uint32_t invalid_state;
    uint32_t value_range;
    uint32_t temp_range;
} ns_bad_frame_counters_t;

typedef struct {
    ns_channel_id_t         channel;
    bool                    seen_valid_state;
    uint32_t                valid_state_frames;
    uint32_t                param_reply_frames;
    uint32_t                bad_frames;
    uint32_t                poll_cancel_count;
    uint32_t                non_monotonic_count;
    uint32_t                duplicate_payload_streak;
    int32_t                 wrap_turn_count;

    uint64_t                first_rx_ts_us;
    uint64_t                last_rx_ts_us;
    uint64_t                last_dt_us;
    uint64_t                min_dt_us;
    uint64_t                max_dt_us;

    uint8_t                 last_raw_data[NS_CAN_MAX_DLC];
    uint32_t                latched_quality_flags;
    uint32_t                live_quality_flags;
    ns_parse_status_t       last_parse_status;
    ns_frame_kind_t         last_frame_kind;

    /* Latest valid decoded state snapshot (preserved across bad frames!). */
    ns_c620_feedback_t      last_c620;
    ns_damiao_feedback_t    last_damiao;
    ns_damiao_param_reply_t last_dm_param;

    /* Extrema relative to initial observation for direction & swing diagnostics. */
    double                  initial_pos_deg;
    double                  min_delta_deg;
    double                  max_delta_deg;
    int16_t                 min_rotor_rpm;
    int16_t                 max_rotor_rpm;
    double                  unwrapped_angle_rad;
} ns_channel_diag_t;

typedef struct {
    ns_channel_id_t    channel;
    ns_timeliness_t    timeliness;
    ns_quality_level_t quality;
    uint64_t           age_us;
    double             age_ms;
    uint32_t           quality_flags;
} ns_channel_health_t;

typedef struct {
    uint64_t                total_frames_ingested;
    uint64_t                total_valid_frames;
    uint64_t                total_param_frames;
    uint64_t                total_bad_frames;
    uint64_t                total_poll_cancels;
    uint64_t                last_bus_rx_ts_us;
    ns_bad_frame_counters_t bad_counts;
    ns_channel_diag_t       channels[NS_ACTUATOR_COUNT];
    ns_power_gate_result_t  power_gate;
} ns_diag_context_t;

void ns_diag_init(ns_diag_context_t *ctx, const ns_vehicle_config_t *cfg);

/* Ingest a raw CAN frame, update channel state, timeliness, wrap tracking, and bad counters. */
ns_parse_status_t ns_diag_ingest_frame(ns_diag_context_t         *ctx,
                                       const ns_vehicle_config_t *cfg,
                                       const ns_can_frame_t      *frame,
                                       ns_parsed_frame_t         *out_parsed);

/* Record an explicit poll timeout / cancel event (e.g. from dynamic hip capture logs). */
void ns_diag_record_poll_cancel(ns_diag_context_t *ctx,
                                ns_channel_id_t    ch,
                                uint64_t           timestamp_us);

/* Evaluate per-channel timeliness and signal quality at query timestamp `now_us`. */
ns_channel_health_t ns_diag_evaluate_channel(const ns_diag_context_t   *ctx,
                                             const ns_vehicle_config_t *cfg,
                                             ns_channel_id_t            ch,
                                             uint64_t                   now_us);

const char *ns_timeliness_str(ns_timeliness_t t);
const char *ns_quality_str(ns_quality_level_t q);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_DIAG_H_ */
