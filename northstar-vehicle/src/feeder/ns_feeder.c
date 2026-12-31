#include "northstar/ns_vehicle_status.h"

ns_feeder_status_t ns_feeder_status(ns_feeder_sample_t sample, uint32_t now_ms, uint32_t timeout_ms) {
    if (!ns_sample_fresh(sample.stamp, now_ms, timeout_ms))
        return NS_FEEDER_UNKNOWN;
    if (sample.fault)
        return NS_FEEDER_FAULT;
    return sample.moving ? NS_FEEDER_BUSY : NS_FEEDER_IDLE;
}
