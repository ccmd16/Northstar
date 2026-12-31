#ifndef NORTHSTAR_NS_VEHICLE_STATUS_H
#define NORTHSTAR_NS_VEHICLE_STATUS_H
#include <stdbool.h>
#include <stdint.h>

/* All samples use the same monotonic millisecond time base, including at wraparound. */
typedef struct {
    uint32_t at_ms;
    bool valid;
} ns_sample_time_t;

static inline bool ns_sample_fresh(ns_sample_time_t stamp, uint32_t now_ms, uint32_t timeout_ms) {
    return stamp.valid && timeout_ms && timeout_ms < INT32_MAX &&
           (uint32_t)(now_ms - stamp.at_ms) <= timeout_ms;
}

typedef struct {
    ns_sample_time_t stamp;
    bool gimbal_allowed;
    bool friction_allowed;
} ns_referee_sample_t;

typedef struct {
    bool online;
    bool gimbal_allowed;
    bool friction_allowed;
} ns_referee_status_t;

ns_referee_status_t ns_referee_status(ns_referee_sample_t sample, uint32_t now_ms, uint32_t timeout_ms);

typedef struct {
    ns_sample_time_t stamp;
    double limit_w;
    double measured_w;
} ns_power_sample_t;

typedef struct {
    bool valid;
    double headroom_w;
} ns_power_status_t;

ns_power_status_t ns_power_status(ns_power_sample_t sample, uint32_t now_ms, uint32_t timeout_ms);

typedef enum { NS_FEEDER_UNKNOWN, NS_FEEDER_IDLE, NS_FEEDER_BUSY, NS_FEEDER_FAULT } ns_feeder_status_t;

typedef struct {
    ns_sample_time_t stamp;
    bool moving;
    bool fault;
} ns_feeder_sample_t;

/* Feedback only. There is no command or automatic feed path. */
ns_feeder_status_t ns_feeder_status(ns_feeder_sample_t sample, uint32_t now_ms, uint32_t timeout_ms);
#endif
