#include "northstar/ns_ground_balance.h"
#include "northstar/ns_ground_model_generated.h"
#include "northstar/ns_ground_stationary_generated.h"

#include <math.h>

typedef struct {
    float zero, minimum, maximum, torque_limit;
    int sign;
} hip_calibration_t;

/* NS14 3e94d8a46661 board readback, active stance calibration. */
static const hip_calibration_t hips[4] = {
    {-1.43148696f, -2.04393005f, -1.20087886f, 9.9f, 1},
    {1.15529871f, -1.38087881f, -0.51465112f, 14.4f, 1},
    {-0.46330205f, -2.02485633f, -1.20087886f, 9.9f, -1},
    {1.70691228f, -1.38087881f, -0.51503259f, 14.4f, -1},
};

static const int wheel_sign[2] = {-1, 1};

static float limited(float value, float limit) {
    if (!isfinite(value))
        return 0.0f;
    return fminf(limit, fmaxf(-limit, value));
}

void ns_ground_radio_error(ns_ground_radio_t *radio) {
    radio->count = 0;
    radio->channels_valid = false;
    ++radio->inhibit_epoch;
    ++radio->fault_epoch;
}

void ns_ground_radio_byte(ns_ground_radio_t *radio, uint8_t byte, uint32_t now) {
    if (radio->count && now - radio->last_byte_ms > 3u)
        ns_ground_radio_error(radio);
    radio->last_byte_ms = now;
    if (!radio->count && byte != 0xc8u)
        return;
    radio->bytes[radio->count++] = byte;
    if (radio->count < 2u)
        return;

    const unsigned length = radio->bytes[1];
    if (length < 2u || length > sizeof(radio->bytes) - 2u) {
        ns_ground_radio_error(radio);
        return;
    }
    if (radio->count < length + 2u)
        return;
    radio->count = 0;
    uint8_t crc = 0;
    for (unsigned i = 2; i <= length; ++i) {
        crc ^= radio->bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0xd5u : 0u));
        }
    }
    if (crc != byte) {
        ns_ground_radio_error(radio);
        return;
    }

    const unsigned type = radio->bytes[2];
    if (type == 0x14u) {
        if (radio->link_quality && now - radio->link_ms > NS_GROUND_LINK_MAX_AGE_MS)
            ns_ground_radio_error(radio);
        radio->link_ms = now;
        radio->link_quality = length == 12u && radio->bytes[5] <= 100u ? radio->bytes[5] : 0u;
        if (!radio->link_quality)
            ns_ground_radio_error(radio);
        return;
    }
    if (type != 0x16u)
        return;
    if (length != 24u) {
        ns_ground_radio_error(radio);
        return;
    }

    const unsigned offset = (NS_GROUND_SA_CHANNEL - 1u) * 11u;
    const unsigned index = 3u + offset / 8u;
    const uint32_t packed = radio->bytes[index] | ((uint32_t)radio->bytes[index + 1u] << 8) |
                            ((uint32_t)radio->bytes[index + 2u] << 16);
    const unsigned sa_raw = (packed >> (offset % 8u)) & 0x7ffu;
    if (sa_raw < 172u || sa_raw > 1811u) {
        ns_ground_radio_error(radio);
        return;
    }
    if (radio->channels_valid && now - radio->channels_ms > NS_GROUND_RC_MAX_AGE_MS)
        ns_ground_radio_error(radio);
    radio->sa_raw = (uint16_t)sa_raw;
    radio->channels_ms = now;
    radio->channels_valid = true;
    if (sa_raw < NS_GROUND_SA_ON_MIN)
        ++radio->inhibit_epoch;
}

bool ns_ground_radio_live(const ns_ground_radio_t *radio, uint32_t now) {
    return radio->channels_valid && now - radio->channels_ms <= NS_GROUND_RC_MAX_AGE_MS &&
           radio->link_quality && now - radio->link_ms <= NS_GROUND_LINK_MAX_AGE_MS;
}

bool ns_ground_radio_sa_on(const ns_ground_radio_t *radio, uint32_t now) {
    return ns_ground_radio_live(radio, now) && radio->sa_raw >= NS_GROUND_SA_ON_MIN;
}

void ns_ground_sa_reset(ns_ground_sa_t *sa, const ns_ground_radio_t *radio) {
    *sa = (ns_ground_sa_t){.fault_epoch = radio->fault_epoch};
}

bool ns_ground_sa_arm_requested(ns_ground_sa_t *sa, const ns_ground_radio_t *radio, uint32_t now) {
    if (!ns_ground_radio_live(radio, now) || sa->fault_epoch != radio->fault_epoch) {
        ns_ground_sa_reset(sa, radio);
        return false;
    }
    if (radio->sa_raw <= NS_GROUND_SA_OFF_MAX) {
        if (!sa->tracking_upper) {
            sa->upper_since_ms = now;
            sa->tracking_upper = true;
        }
        if (now - sa->upper_since_ms >= 120u)
            sa->ready_for_lower = true;
        return false;
    }
    sa->tracking_upper = false;
    if (radio->sa_raw < NS_GROUND_SA_ON_MIN || !sa->ready_for_lower)
        return false;
    sa->ready_for_lower = false;
    return true;
}

float ns_ground_wheel_speed(unsigned wheel, int16_t rotor_rpm) {
    /* Ratio and output polarity carried over from the tracked Northstar hardware profile. */
    return wheel_sign[wheel] * rotor_rpm * (0.104719755f * 17.0f / 268.0f) * NS_GROUND_WHEEL_RADIUS_M;
}

float ns_ground_hip_angle(unsigned hip, float raw_rad) {
    return remainderf(raw_rad - hips[hip].zero, 6.283185307f) * hips[hip].sign;
}

bool ns_ground_hip_in_range(unsigned hip, float angle) {
    return angle >= hips[hip].minimum && angle <= hips[hip].maximum;
}

float ns_ground_stationary_torque(float displacement, float pitch_error, float pitch_rate,
                                  const float wheel_speeds[2], float previous_torque, float dt) {
    const float velocity = 0.5f * (wheel_speeds[0] + wheel_speeds[1]);
    const float request =
        -(ns_ground_stationary_gain[0] * displacement + ns_ground_stationary_gain[1] * velocity +
          ns_ground_stationary_gain[2] * pitch_error + ns_ground_stationary_gain[3] * pitch_rate);
    if (!isfinite(request))
        return 0.0f;

    const float direction = request >= 0.0f ? 1.0f : -1.0f;
    const float leading_speed = fmaxf(direction * wheel_speeds[0], direction * wheel_speeds[1]);
    const float scale = fminf(1.0f, fmaxf(0.0f, (NS_GROUND_STATIONARY_SPEED_NO_ACCEL_M_S - leading_speed) /
                                                    (NS_GROUND_STATIONARY_SPEED_NO_ACCEL_M_S -
                                                     NS_GROUND_STATIONARY_SPEED_FADE_M_S)));
    const float nm_per_amp = fminf(ns_ground_wheel_nm_per_amp[0], ns_ground_wheel_nm_per_amp[1]);
    const float ramp = 2.0f * nm_per_amp * NS_GROUND_STATIONARY_CURRENT_RISE_A_S * dt;
    const float slew_limit = fmaxf(0.0f, direction * previous_torque) + ramp;
    const float speed_limit = 2.0f * nm_per_amp * NS_GROUND_STATIONARY_CURRENT_A * scale;
    return limited(request, fminf(slew_limit, speed_limit));
}

ns_ground_frame_t ns_ground_wheel_frame(float torque) {
    ns_ground_frame_t frame = {.id = 0x200};
    for (unsigned i = 0; i < 2; ++i) {
        const float cap = fminf(NS_GROUND_STATIONARY_CURRENT_A, ns_ground_wheel_limit_a[i]);
        const float amps = limited(0.5f * torque / ns_ground_wheel_nm_per_amp[i], cap);
        const uint16_t cmd = (uint16_t)(int16_t)(amps * 819.2f * wheel_sign[i]);
        frame.data[2u * i] = (uint8_t)(cmd >> 8);
        frame.data[2u * i + 1u] = (uint8_t)cmd;
    }
    return frame;
}

ns_ground_frame_t ns_ground_hip_hold_frame(unsigned hip, float target, float angle, float raw_rate,
                                           float ramp) {
    const hip_calibration_t *axis = &hips[hip];
    const float joint = 280.0f * (target - angle) - 4.0f * raw_rate * axis->sign;
    const float torque = limited(joint, axis->torque_limit) * axis->sign * ramp;
    const unsigned code = (unsigned)((torque + 54.0f) * (4095.0f / 108.0f) + 0.5f);
    ns_ground_frame_t frame = {.id = (uint16_t)(3u + hip), .data = {0x80, 0, 0x80, 0, 0, 0}};
    frame.data[6] = (uint8_t)(code >> 8);
    frame.data[7] = (uint8_t)code;
    return frame;
}

ns_ground_frame_t ns_ground_hip_service_frame(unsigned hip, bool enable) {
    ns_ground_frame_t frame = {.id = (uint16_t)(3u + hip), .data = {255, 255, 255, 255, 255, 255, 255}};
    frame.data[7] = enable ? 0xfcu : 0xfdu;
    return frame;
}

ns_ground_frame_t ns_ground_hip_query_frame(unsigned hip) {
    return (ns_ground_frame_t){.id = 0x7ff, .data = {(uint8_t)(3u + hip), 0, 0xcc}};
}
