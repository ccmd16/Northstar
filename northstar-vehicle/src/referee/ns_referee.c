#include "northstar/ns_vehicle_status.h"

ns_referee_status_t ns_referee_status(ns_referee_sample_t sample, uint32_t now_ms, uint32_t timeout_ms) {
    if (!ns_sample_fresh(sample.stamp, now_ms, timeout_ms))
        return (ns_referee_status_t){0};
    return (ns_referee_status_t){
        .online = true,
        .gimbal_allowed = sample.gimbal_allowed,
        .friction_allowed = sample.friction_allowed,
    };
}
