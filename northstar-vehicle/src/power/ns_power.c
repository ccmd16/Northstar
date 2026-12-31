#include "northstar/ns_vehicle_status.h"

#include <math.h>

/* Both input fields must describe the same supply domain. Negative headroom is preserved. */
ns_power_status_t ns_power_status(ns_power_sample_t sample, uint32_t now_ms, uint32_t timeout_ms) {
    if (!ns_sample_fresh(sample.stamp, now_ms, timeout_ms) || !isfinite(sample.limit_w) ||
        sample.limit_w <= 0.0 || !isfinite(sample.measured_w) || sample.measured_w < 0.0)
        return (ns_power_status_t){0};
    return (ns_power_status_t){.valid = true, .headroom_w = sample.limit_w - sample.measured_w};
}
