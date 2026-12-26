#include <stdio.h>
#include <stdlib.h>

#define main mc02_ground_entry_for_test
#include "../firmware/main_ground_balance.c"
#undef main

static uint32_t now_ms = 10u, transmissions, disconnections;
static bool connected, cancel_query;
static ns_ground_frame_t sent[32];

#define CHECK(x)                                                                                           \
    do {                                                                                                   \
        if (!(x)) {                                                                                        \
            fprintf(stderr, "Line %d: %s\n", __LINE__, #x);                                                \
            exit(1);                                                                                       \
        }                                                                                                  \
    } while (0)

void mc02_clock_init(void) {}
uint32_t mc02_cycles(void) {
    return 64000u * now_ms;
}
uint32_t mc02_uptime_ms(void) {
    return now_ms;
}
bool mc02_watchdog_start(void) {
    return true;
}
void mc02_watchdog_feed(void) {}
void mc02_rc_init(void) {}
void mc02_rc_read(ns_ground_radio_t *state) {
    (void)state;
}
bool mc02_can_init(void) {
    return true;
}
bool mc02_can_connect(void) {
    connected = true;
    return true;
}
void mc02_can_disconnect(void) {
    connected = false;
    ++disconnections;
}
bool mc02_can_healthy(void) {
    return true;
}
bool mc02_can_read(ns_can_frame_t *frame) {
    (void)frame;
    return false;
}
mc02_can_tx_result_t mc02_can_send(const ns_ground_frame_t *frame) {
    CHECK(connected && transmissions < sizeof(sent) / sizeof(sent[0]));
    if (cancel_query && frame->id == 0x7ff) {
        cancel_query = false;
        return MC02_CAN_CANCELLED;
    }
    sent[transmissions++] = *frame;
    return MC02_CAN_SENT;
}
bool mc02_imu_init(void) {
    return true;
}
void mc02_imu_poll(void) {}
bool mc02_imu_read(float a[3], float g[3]) {
    (void)a;
    (void)g;
    return false;
}

static void feed(uint8_t *data, unsigned size) {
    unsigned crc = 0u;
    for (unsigned i = 2; i < size - 1u; ++i) {
        crc ^= (unsigned)data[i] << 8;
        for (unsigned bit = 0; bit < 8u; ++bit) {
            crc <<= 1;
            if (crc & 0x10000u)
                crc ^= 0x1d500u;
        }
    }
    data[size - 1u] = (uint8_t)(crc >> 8);
    for (unsigned i = 0; i < size; ++i)
        ns_ground_radio_byte(&radio, data[i], now_ms);
}

static void sa_position(unsigned value) {
    uint8_t packet[26] = {0xc8, 24, 0x16};
    for (unsigned bit = 0; bit < 11u; ++bit) {
        if (value & (1u << bit))
            packet[3u + (44u + bit) / 8u] |= (uint8_t)(1u << ((44u + bit) % 8u));
    }
    feed(packet, sizeof(packet));
    CHECK(radio.sa_raw == value && radio.channels_valid);
}

static void ready_sensors(uint8_t hip_state) {
    for (unsigned i = 0; i < 6u; ++i) {
        motors[i].seen = true;
        motors[i].healthy = true;
        motors[i].timestamp_ms = now_ms;
        motors[i].state = i < 2u ? 0u : hip_state;
        motors[i].angle = 0.0f;
        if (i >= 2u)
            motors[i].angle = ns_ground_hip_target[i - 2u] + (i % 2u ? -0.07f : 0.07f);
    }
}

static void qualify_upper(void) {
    uint8_t link[14] = {0xc8, 12, 0x14, 30, 30, 100};
    feed(link, sizeof(link));
    for (unsigned i = 0; i <= 4; ++i) {
        sa_position(191);
        control_step(now_ms, 0.003f);
        CHECK(phase == GROUND_WAIT && !connected);
        if (i < 4u)
            now_ms += 30u;
    }
    CHECK(sa.ready_for_lower);
}

int main(void) {
    init_flags = INIT_ALL;
    imu_ready = true;
    ready_sensors(NS_DM_STATE_DISABLED);
    uint8_t link[14] = {0xc8, 12, 0x14, 30, 30, 100};
    feed(link, sizeof(link));
    CHECK(radio.link_quality == 100);
    sa_position(1792);
    CHECK(ns_ground_radio_sa_on(&radio, now_ms));
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 0 && phase == GROUND_WAIT);

    sa_position(191);
    CHECK(!ns_ground_radio_sa_on(&radio, now_ms));
    control_step(now_ms, 0.003f);
    sa_position(1792);
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 0 && phase == GROUND_WAIT);

    qualify_upper();
    sa_position(992);
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 0 && phase == GROUND_WAIT);
    sa_position(1792);
    ready_sensors(NS_DM_STATE_DISABLED);
    control_step(now_ms, 0.003f);
    CHECK(connected && transmissions == 0 && phase == GROUND_POLL);

    motors[2].seen = false;
    cancel_query = true;
    control_step(now_ms, 0.003f);
    CHECK(connected && !motion_possible && phase == GROUND_POLL && transmissions == 0);
    control_step(now_ms, 0.003f);
    CHECK(phase == GROUND_POLL && transmissions == 1 && sent[0].id == 0x7ff);
    CHECK(sent[0].data[0] == 4u && sent[0].data[2] == 0xccu);
    ready_sensors(NS_DM_STATE_DISABLED);
    pitch = 0.012f;
    control_step(now_ms, 0.003f);
    CHECK(phase == GROUND_HIP_ENABLE && transmissions == 5 && motion_possible);
    CHECK(pitch_ref == pitch);
    for (unsigned i = 0; i < 4u; ++i) {
        CHECK(hip_hold[i] == motors[i + 2u].angle);
        CHECK(fabsf(hip_hold[i] - ns_ground_hip_target[i]) > 0.06f);
        CHECK(sent[i + 1u].id == 3u + i && sent[i + 1u].data[7] == 0xfcu);
    }
    ready_sensors(NS_DM_STATE_ENABLED);
    pitch += 0.034906585f;
    control_step(now_ms, 0.003f);
    CHECK(phase == GROUND_RUN && transmissions == 10 && sent[5].id == 0x200);
    CHECK((int16_t)((sent[5].data[0] << 8) | sent[5].data[1]) < 0);
    CHECK((int16_t)((sent[5].data[2] << 8) | sent[5].data[3]) > 0);
    const ns_ground_frame_t hold = ns_ground_hip_hold_frame(0u, hip_hold[0], hip_hold[0], 0.0f, 1.0f);
    CHECK(hold.id == 3u && hold.data[6] == 8u && hold.data[7] == 0u);
    const float stationary_wheels[2] = {0.0f, 0.0f};
    const float first = ns_ground_stationary_torque(0.0f, 0.1f, 0.0f, stationary_wheels, 0.0f, 0.003f);
    CHECK(fabsf(first - 2.0f * 0.24628237f * 35.0f * 0.003f) < 0.0001f);
    float full_torque = first;
    for (unsigned i = 0; i < 30u; ++i) {
        full_torque = ns_ground_stationary_torque(0.0f, 0.1f, 0.0f, stationary_wheels, full_torque, 0.003f);
    }
    CHECK(fabsf(full_torque - 2.0f * 0.24628237f * 2.0f) < 0.0001f);
    const ns_ground_frame_t saturated = ns_ground_wheel_frame(5.0f);
    CHECK((int16_t)((saturated.data[0] << 8) | saturated.data[1]) == -1638);
    CHECK((int16_t)((saturated.data[2] << 8) | saturated.data[3]) == 1638);
    const float one_wheel_fast[2] = {0.23f, 0.0f};
    CHECK(ns_ground_stationary_torque(0.0f, 0.1f, 0.0f, one_wheel_fast, full_torque, 0.003f) == 0.0f);
    const float slowing =
        ns_ground_stationary_torque(0.0f, -0.1f, 0.0f, one_wheel_fast, full_torque, 0.003f);
    CHECK(slowing < 0.0f && fabsf(slowing + first) < 0.0001f);

    sa_position(191);
    sa_position(1792); /* A later frame in the same cycle must not hide the stop. */
    control_step(now_ms, 0.003f);
    CHECK(phase == GROUND_WAIT && !connected && !motion_possible && transmissions == 15 &&
          disconnections == 1);
    CHECK(sent[10].id == 0x200);
    for (unsigned i = 0; i < 8u; ++i)
        CHECK(sent[10].data[i] == 0);
    for (unsigned i = 0; i < 4u; ++i)
        CHECK(sent[11u + i].data[7] == 0xfdu);
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 15);

    qualify_upper();
    now_ms += 61;
    sa_position(1792); /* Recovered channel arrives before another control step. */
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 15);

    qualify_upper();
    sa_position(1792);
    ready_sensors(NS_DM_STATE_DISABLED);
    imu_ready = false;
    control_step(now_ms, 0.003f);
    imu_ready = true;
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 15);

    qualify_upper();
    sa_position(1792);
    ready_sensors(NS_DM_STATE_DISABLED);
    motors[2].angle = -2.482f;
    control_step(now_ms, 0.003f);
    CHECK(connected && phase == GROUND_POLL);
    control_step(now_ms, 0.003f);
    CHECK(!connected && !motion_possible && reason == STOP_POSE && transmissions == 15);

    qualify_upper();
    sa_position(1792);
    ready_sensors(NS_DM_STATE_DISABLED);
    control_step(now_ms, 0.003f);
    CHECK(connected && transmissions == 15);
    now_ms += 61;
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 15);
    sa_position(1792);
    ready_sensors(NS_DM_STATE_DISABLED);
    control_step(now_ms, 0.003f);
    CHECK(!connected && transmissions == 15);
    puts("Measured pose, slow wheel current, per-wheel speed fade, SA stop and link loss passed.");
    return 0;
}
