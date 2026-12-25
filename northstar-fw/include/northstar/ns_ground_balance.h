#ifndef NS_GROUND_BALANCE_H
#define NS_GROUND_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

enum {
    /* Verified on this ELRS transmitter: SA on CH5, upper 191, lower 1792. */
    NS_GROUND_SA_CHANNEL = 5,
    NS_GROUND_SA_OFF_MAX = 429,
    NS_GROUND_SA_ON_MIN = 1551,
    NS_GROUND_RC_MAX_AGE_MS = 60,
    NS_GROUND_LINK_MAX_AGE_MS = 300,
};

typedef struct {
    uint8_t bytes[64];
    unsigned count;
    uint32_t last_byte_ms, channels_ms, link_ms, inhibit_epoch, fault_epoch;
    uint16_t sa_raw;
    uint8_t link_quality;
    bool channels_valid;
} ns_ground_radio_t;

typedef struct {
    uint32_t fault_epoch, upper_since_ms;
    bool tracking_upper, ready_for_lower;
} ns_ground_sa_t;

typedef struct {
    uint16_t id;
    uint8_t data[8];
} ns_ground_frame_t;

void ns_ground_radio_byte(ns_ground_radio_t *radio, uint8_t byte, uint32_t now_ms);
void ns_ground_radio_error(ns_ground_radio_t *radio);
bool ns_ground_radio_live(const ns_ground_radio_t *radio, uint32_t now_ms);
bool ns_ground_radio_sa_on(const ns_ground_radio_t *radio, uint32_t now_ms);
void ns_ground_sa_reset(ns_ground_sa_t *sa, const ns_ground_radio_t *radio);
bool ns_ground_sa_arm_requested(ns_ground_sa_t *sa, const ns_ground_radio_t *radio, uint32_t now_ms);
float ns_ground_wheel_speed(unsigned wheel, int16_t rotor_rpm);
float ns_ground_hip_angle(unsigned hip, float raw_rad);
bool ns_ground_hip_in_range(unsigned hip, float angle);
float ns_ground_stationary_torque(float displacement, float pitch_error, float pitch_rate,
                                  const float wheel_speeds[2], float previous_torque, float dt);
ns_ground_frame_t ns_ground_wheel_frame(float torque);
ns_ground_frame_t ns_ground_hip_hold_frame(unsigned hip, float target, float angle, float raw_rate,
                                           float ramp);
ns_ground_frame_t ns_ground_hip_service_frame(unsigned hip, bool enable);
ns_ground_frame_t ns_ground_hip_query_frame(unsigned hip);

#endif
