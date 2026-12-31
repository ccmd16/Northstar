#include "mc02_ground_io.h"

#include "northstar/ns_ground_model_generated.h"
#include "northstar/ns_protocol.h"

#include <math.h>

enum { GROUND_WAIT, GROUND_POLL, GROUND_HIP_ENABLE, GROUND_RUN };
enum { STOP_NONE, STOP_RADIO, STOP_IMU, STOP_CAN, STOP_POSE, STOP_MOTOR, STOP_TIMING };
enum { INIT_IMU = 1, INIT_CAN = 2, INIT_WATCHDOG = 4, INIT_ALL = 7 };

/* Read-only telemetry for inspection through SWD. */
typedef struct {
    uint32_t magic, version, init_flags, now_ms, phase, stop_reason;
    uint32_t imu_ready, sa_raw, rc_live, sa_ready, drive_possible, motor_mask;
    uint32_t tx_frames, sa_channel;
    int32_t pitch_mrad, roll_mrad, velocity_mm_s, displacement_mm, pitch_ref_mrad;
    int32_t hip_mrad[4];
    uint32_t balance_active_ms;
    int32_t wheel_speed_mm_s[2], wheel_command_mnm;
} ground_mailbox_t;

__attribute__((section(".ns_swd_mailbox"), used)) volatile ground_mailbox_t g_ground_mailbox;

typedef struct {
    uint32_t timestamp_ms;
    float angle, speed;
    uint8_t state;
    bool seen, healthy;
} motor_sample_t;

static ns_vehicle_config_t parse_config;
static ns_ground_radio_t radio;
static ns_ground_sa_t sa;
static motor_sample_t motors[6];
static uint32_t init_flags, phase, reason, phase_ms, radio_epoch;
static uint32_t cur_tx_count;
static uint32_t balance_active_ms;
static unsigned next_hip_query;
static bool motion_possible, imu_ready;
static float pitch, roll, pitch_rate, pitch_ref, displacement;
static float hip_hold[4];
static float wheel_command;

static float average_speed(void) {
    return 0.5f * (motors[0].speed + motors[1].speed);
}

static void update_motors(void) {
    ns_can_frame_t frame;
    for (unsigned i = 0; i < 12u && mc02_can_read(&frame); ++i) {
        ns_parsed_frame_t data;
        const ns_parse_status_t status = ns_protocol_parse_frame(&parse_config, &frame, &data);
        if (status != NS_PARSE_OK || (data.kind != NS_FRAME_C620_STATE && data.kind != NS_FRAME_DM_STATE))
            continue;
        motor_sample_t *sample = &motors[data.channel];
        sample->seen = true;
        sample->timestamp_ms = (uint32_t)(frame.timestamp_us / 1000u);
        if (data.kind == NS_FRAME_C620_STATE) {
            sample->speed = ns_ground_wheel_speed(data.channel, data.payload.c620.rotor_rpm);
            sample->healthy = data.payload.c620.temperature_c < 60;
        } else {
            const ns_damiao_feedback_t *hip = &data.payload.damiao;
            sample->state = hip->state_code;
            sample->angle = ns_ground_hip_angle(data.channel - 2u, (float)hip->position_rad);
            sample->speed = (float)hip->velocity_rad_s;
            sample->healthy =
                hip->state_code <= NS_DM_STATE_ENABLED && hip->mos_temp_c < 65 && hip->rotor_temp_c < 65;
        }
    }
}

static void update_attitude(void) {
    static unsigned stationary;
    static float bias[3], initial_pitch, initial_roll;
    static uint32_t last_valid_ms;
    const uint32_t now = mc02_uptime_ms();
    float a[3], g[3];
    if (!mc02_imu_read(a, g)) {
        if (now - last_valid_ms > 9u) {
            stationary = 0;
            imu_ready = false;
        }
        return;
    }
    const float dt = 0.001f * (now - last_valid_ms);
    last_valid_ms = now;
    const float norm2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    const float gravity_pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2]));
    const float gravity_roll = atan2f(a[1], a[2]);
    if (stationary < 700u) {
        if (!stationary) {
            initial_pitch = gravity_pitch;
            initial_roll = gravity_roll;
            for (unsigned i = 0; i < 3; ++i)
                bias[i] = 0.0f;
        }
        if (norm2 < 0.92f || norm2 > 1.08f || fabsf(initial_pitch - gravity_pitch) > 0.025f ||
            fabsf(initial_roll - gravity_roll) > 0.025f ||
            fabsf(g[0]) + fabsf(g[1]) + fabsf(g[2]) > 0.08f) {
            stationary = 0;
            return;
        }
        for (unsigned i = 0; i < 3; ++i)
            bias[i] += g[i] / 700.0f;
        ++stationary;
        pitch = gravity_pitch;
        roll = gravity_roll;
        pitch_rate = 0.0f;
        imu_ready = stationary == 700u;
        return;
    }
    if (norm2 < 0.16f || norm2 > 5.76f || !(dt > 0.0f && dt <= 0.009f)) {
        stationary = 0;
        imu_ready = false;
        return;
    }
    for (unsigned i = 0; i < 3; ++i)
        g[i] -= bias[i];
    pitch_rate = g[1] * cosf(roll) - g[2] * sinf(roll);
    pitch += pitch_rate * dt;
    roll += (g[0] + tanf(pitch) * (g[1] * sinf(roll) + g[2] * cosf(roll))) * dt;
    if (norm2 > 0.83f && norm2 < 1.19f) {
        const float correction = dt * (phase == GROUND_WAIT ? 4.0f : 0.8f);
        pitch += correction * (gravity_pitch - pitch);
        roll += correction * (gravity_roll - roll);
    }
    imu_ready = isfinite(pitch) && isfinite(roll) && fabsf(pitch) < 0.85f && fabsf(roll) < 0.85f;
    if (!imu_ready) {
        stationary = 0;
        pitch = 0.0f;
        roll = 0.0f;
        pitch_rate = 0.0f;
    }
}

static bool fresh_motor(unsigned i, uint32_t now) {
    const motor_sample_t *m = &motors[i];
    return m->seen && m->healthy && now - m->timestamp_ms <= (i < 2u ? 12u : 35u);
}

static bool wheels_ready(uint32_t now) {
    return fresh_motor(0, now) && fresh_motor(1, now);
}

static bool hips_ready(uint32_t now, bool enabled) {
    for (unsigned i = 0; i < 4u; ++i) {
        const motor_sample_t *m = &motors[i + 2u];
        if (!fresh_motor(i + 2u, now) || m->state != (enabled ? NS_DM_STATE_ENABLED : NS_DM_STATE_DISABLED))
            return false;
    }
    return true;
}

static bool hip_pose_valid(bool before_torque, bool already_captured) {
    for (unsigned i = 0; i < 4u; ++i) {
        const motor_sample_t *m = &motors[i + 2u];
        if (!ns_ground_hip_in_range(i, m->angle))
            return false;
        if (before_torque && fabsf(m->speed) > 0.35f)
            return false;
        if (already_captured && fabsf(m->angle - hip_hold[i]) > 0.045f)
            return false;
    }
    return true;
}

static void stop(unsigned fault) {
    if (phase == GROUND_RUN)
        balance_active_ms = mc02_uptime_ms() - phase_ms;
    wheel_command = 0.0f;
    if (motion_possible) {
        /* A running system gets zero wheel current and disabled hips before TX is detached. */
        const ns_ground_frame_t wheel_zero = ns_ground_wheel_frame(0.0f);
        if (mc02_can_send(&wheel_zero) == MC02_CAN_SENT)
            ++cur_tx_count;
        for (unsigned i = 0; i < 4u; ++i) {
            const ns_ground_frame_t disable = ns_ground_hip_service_frame(i, false);
            if (mc02_can_send(&disable) == MC02_CAN_SENT)
                ++cur_tx_count;
        }
    }
    mc02_can_disconnect();
    motion_possible = false;
    phase = GROUND_WAIT;
    reason = fault;
    ns_ground_sa_reset(&sa, &radio);
}

static bool radio_ok(uint32_t now) {
    return ns_ground_radio_sa_on(&radio, now) && radio_epoch == radio.inhibit_epoch;
}

static bool controlled_send(ns_ground_frame_t frame, bool query) {
    mc02_rc_read(&radio);
    if (!radio_ok(mc02_uptime_ms())) {
        stop(STOP_RADIO);
        return false;
    }
    const mc02_can_tx_result_t result = mc02_can_send(&frame);
    if (result == MC02_CAN_SENT) {
        ++cur_tx_count;
        return true;
    }
    if (query && result == MC02_CAN_CANCELLED && mc02_can_healthy())
        return true;
    stop(STOP_CAN);
    return false;
}

static void control_step(uint32_t now, float dt) {
    if (phase == GROUND_WAIT) {
        if (!ns_ground_sa_arm_requested(&sa, &radio, now) || init_flags != INIT_ALL)
            return;
        if (!imu_ready) {
            reason = STOP_IMU;
            return;
        }
        if (!mc02_can_healthy()) {
            reason = STOP_CAN;
            return;
        }
        if (!wheels_ready(now)) {
            reason = STOP_MOTOR;
            return;
        }
        if (fabsf(pitch) > 0.6f || fabsf(roll) > 0.12f || fabsf(pitch_rate) > 0.10f ||
            fabsf(motors[0].speed) > 0.035f || fabsf(motors[1].speed) > 0.035f) {
            reason = STOP_POSE;
            return;
        }
        radio_epoch = radio.inhibit_epoch;
        pitch_ref = pitch;
        displacement = 0.0f;
        wheel_command = 0.0f;
        balance_active_ms = 0;
        next_hip_query = 0u;
        if (!mc02_can_connect()) {
            stop(STOP_CAN);
            return;
        }
        phase = GROUND_POLL;
        phase_ms = now;
        reason = STOP_NONE;
        return;
    }
    if (!radio_ok(now)) {
        stop(STOP_RADIO);
        return;
    }
    if (!imu_ready) {
        stop(STOP_IMU);
        return;
    }
    if (!mc02_can_healthy()) {
        stop(STOP_CAN);
        return;
    }
    if (!(dt > 0.0025f && dt < 0.0035f)) {
        stop(STOP_TIMING);
        return;
    }
    if (!wheels_ready(now)) {
        stop(STOP_MOTOR);
        return;
    }
    if (fabsf(pitch - pitch_ref) > 0.14f || fabsf(roll) > 0.18f || fabsf(displacement) > 0.14f ||
        fabsf(motors[0].speed) > 0.65f || fabsf(motors[1].speed) > 0.65f) {
        stop(STOP_POSE);
        return;
    }

    if (phase == GROUND_POLL || phase == GROUND_HIP_ENABLE) {
        if (now - phase_ms > 100u) {
            stop(STOP_MOTOR);
            return;
        }
        const bool enabling = phase == GROUND_HIP_ENABLE;
        if (!hips_ready(now, enabling)) {
            const ns_ground_frame_t query = ns_ground_hip_query_frame(next_hip_query);
            next_hip_query = (next_hip_query + 1u) % 4u;
            (void)controlled_send(query, true);
            return;
        }
        if (!hip_pose_valid(true, enabling) || fabsf(pitch - pitch_ref) > 0.035f ||
            fabsf(pitch_rate) > 0.10f || fabsf(average_speed()) > 0.035f) {
            stop(STOP_POSE);
            return;
        }
        if (!enabling) {
            pitch_ref = pitch;
            for (unsigned i = 0; i < 4u; ++i)
                hip_hold[i] = motors[i + 2u].angle;
            motion_possible = true;
            for (unsigned i = 0; i < 4u; ++i) {
                if (!controlled_send(ns_ground_hip_service_frame(i, true), false))
                    return;
            }
            phase = GROUND_HIP_ENABLE;
            phase_ms = now;
            return;
        }
        phase = GROUND_RUN;
        phase_ms = now;
    }
    if (!hips_ready(now, true)) {
        stop(STOP_MOTOR);
        return;
    }
    if (!hip_pose_valid(false, false)) {
        stop(STOP_POSE);
        return;
    }
    const float v = average_speed();
    const float wheel_speeds[2] = {motors[0].speed, motors[1].speed};
    wheel_command = ns_ground_stationary_torque(displacement, pitch - pitch_ref, pitch_rate, wheel_speeds,
                                                wheel_command, dt);
    balance_active_ms = now - phase_ms;
    displacement += v * dt;
    if (!controlled_send(ns_ground_wheel_frame(wheel_command), false))
        return;
    const float ramp = fminf(1.0f, 0.005f * (now - phase_ms));
    for (unsigned i = 0; i < 4u; ++i) {
        if (!controlled_send(
                ns_ground_hip_hold_frame(i, hip_hold[i], motors[i + 2u].angle, motors[i + 2u].speed, ramp),
                false))
            return;
    }
}

static void publish(uint32_t now) {
    g_ground_mailbox.now_ms = now;
    g_ground_mailbox.phase = phase;
    g_ground_mailbox.stop_reason = reason;
    g_ground_mailbox.imu_ready = imu_ready;
    g_ground_mailbox.sa_raw = radio.sa_raw;
    g_ground_mailbox.rc_live = ns_ground_radio_live(&radio, now);
    g_ground_mailbox.sa_ready = sa.ready_for_lower;
    g_ground_mailbox.drive_possible = motion_possible;
    g_ground_mailbox.tx_frames = cur_tx_count;
    g_ground_mailbox.pitch_mrad = (int32_t)(pitch * 1000.0f);
    g_ground_mailbox.roll_mrad = (int32_t)(roll * 1000.0f);
    g_ground_mailbox.velocity_mm_s = (int32_t)(average_speed() * 1000.0f);
    g_ground_mailbox.balance_active_ms = balance_active_ms;
    g_ground_mailbox.wheel_speed_mm_s[0] = (int32_t)(motors[0].speed * 1000.0f);
    g_ground_mailbox.wheel_speed_mm_s[1] = (int32_t)(motors[1].speed * 1000.0f);
    g_ground_mailbox.wheel_command_mnm = (int32_t)(wheel_command * 1000.0f);
    g_ground_mailbox.displacement_mm = (int32_t)(displacement * 1000.0f);
    g_ground_mailbox.pitch_ref_mrad = (int32_t)(pitch_ref * 1000.0f);
    uint32_t mask = 0;
    for (unsigned i = 0; i < 6u; ++i) {
        if (fresh_motor(i, now))
            mask |= 1u << i;
        if (i >= 2u)
            g_ground_mailbox.hip_mrad[i - 2u] = (int32_t)(motors[i].angle * 1000.0f);
    }
    g_ground_mailbox.motor_mask = mask;
}

int main(void) {
    mc02_clock_init();
    ns_config_init_stage07_baseline(&parse_config);
    mc02_rc_init();
    if (mc02_can_init())
        init_flags |= INIT_CAN;
    if (mc02_imu_init())
        init_flags |= INIT_IMU;
    if (mc02_watchdog_start())
        init_flags |= INIT_WATCHDOG;
    g_ground_mailbox.magic = 0x47424d43u;
    g_ground_mailbox.version = 3u;
    g_ground_mailbox.sa_channel = NS_GROUND_SA_CHANNEL;
    g_ground_mailbox.init_flags = init_flags;

    uint32_t last_tick = mc02_cycles();
    for (;;) {
        mc02_rc_read(&radio);
        if (phase != GROUND_WAIT && !radio_ok(mc02_uptime_ms()))
            stop(STOP_RADIO);
        if (init_flags & INIT_IMU)
            mc02_imu_poll();
        if (init_flags & INIT_CAN)
            update_motors();
        const uint32_t tick = mc02_cycles();
        const uint32_t elapsed = tick - last_tick;
        if (elapsed < NS_GROUND_PERIOD_US * 64u)
            continue;
        last_tick = tick;
        if (init_flags & INIT_IMU)
            update_attitude();
        const uint32_t now = mc02_uptime_ms();
        control_step(now, elapsed / 64000000.0f);
        if (init_flags & INIT_WATCHDOG)
            mc02_watchdog_feed();
        publish(now);
    }
}
