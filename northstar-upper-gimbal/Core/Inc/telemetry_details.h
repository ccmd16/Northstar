#ifndef MC02_TELEMETRY_DETAILS_H
#define MC02_TELEMETRY_DETAILS_H

#include "telemetry_v4.h"
#include <assert.h>
#include <stdint.h>
#include <stddef.h>

#define UART10_TELEMETRY_BAUD 921600U
#define UART10_DEFAULT_RATE_HZ 100U
#define UART10_DEFAULT_PERIOD_MS (1000U / UART10_DEFAULT_RATE_HZ)

#define V4_DETAIL_VERSION 0x44U
#define V4_DETAIL_BYTES 48U
#define V4_DETAIL_MAX_BATCH 4U
#define V4_FRICTION_CURRENT_UNKNOWN INT16_MIN
#define V4_FRICTION_TEMP_UNKNOWN UINT8_MAX

enum {
    V4_BUS, V4_WHEELS, V4_DRIVE, V4_YAW, V4_PITCH, V4_FRICTION, V4_FEEDER, V4_SYSTEM,
    V4_HI91, V4_ATTITUDE, V4_LINKS, V4_NAV, V4_MECHANISM, V4_TUNING, V4_GAINS, V4_AXIS,
    V4_TOPIC_COUNT
};

static const char *const v4_causes[] = {
    "NONE", "WATCHDOG", "SPI_INIT", "IMU_ID", "IMU_CONFIG", "UART_INIT", "STOP", "CAN1",
    "STATUS_RX", "MOTOR", "ANGLE_RX", "ENABLE", "DISABLED", "CONTROL", "TORQUE",
    "LOOP_TIMEOUT", "UNVERIFIED", "LINK_LOST", "NO_TURN", "CAN", "IMU_IO", "GYRO_STALE",
    "IMU_LIMIT", "FRAME", "RX_GAP", "HOT", "CURRENT", "MOVING", "SPEED", "REVERSE",
    "OFFLINE", "TX_FAILED", "TX_TIMEOUT", "REJECTED", "PRECHECK", "STALL", "TRACKING",
    "YAW_ERR", "TX_ERROR", "TX", "CONFLICT", "RX", "LOOP", "OVERTEMP", "OVERSPEED"
};

#pragma pack(push, 1)
typedef struct {
    uint32_t tx_count, tx_errors, rx_count, rx_errors, lost;
    uint8_t tec, rec, flags, fill;
} v4_bus_t;

typedef struct {
    uint16_t angle;
    int16_t rpm, current, cmd;
    uint8_t temp, online;
    uint16_t age_ms;
    uint32_t rx_frames;
    float target_rpm, rpm_lpf;
} v4_friction_t;

typedef struct {
    v4_bus_t bus[2];
    struct {
        int32_t position;
        float notch_rpm;
        int16_t average;
        uint16_t age_ms;
    } wheels[4];
    struct {
        float forward_rpm, right_rpm, turn_rpm;
        float ff_forward, ff_right, ff_turn;
        float hold_rad, chassis_rate;
        uint32_t wheel_rx[4];
    } drive;
    struct {
        uint16_t pos_raw, vel_raw, torque_raw, angle_age_ms;
        uint32_t angle_frames, bad_frames, enables, controls, tx_errors, stop_ms;
        float hold_deg, chassis_lpf, tmax;
        uint16_t timeout_ticks;
        uint8_t checked, timeout_write;
    } yaw;
    struct {
        uint16_t pos_raw, vel_raw, torque_raw, rid51_age_ms;
        uint8_t mos_temp, coil_temp, checked, output;
        uint32_t rx_frames, bad_frames, tx_errors;
        float pmax, vmax, tmax, enc_raw, rid51_raw, integral;
    } pitch;
    v4_friction_t friction[2];
    struct {
        uint32_t frames, bad, conflicts, unload_ms;
        int32_t position;
        int16_t rpm, cmd, current, target, peak_cmd, unload_rpm;
        uint16_t age_ms, angle;
        float filtered, integral;
        uint8_t ready, pending, starting, braking;
    } feeder;
    struct {
        uint32_t drive_acks, zero_acks, fault_ms, chassis_count, uart_tx_errors, uart_missed;
        int16_t fault_rpm, fault_cmd, trial_target;
        uint16_t control_dt_ms;
        uint8_t fault_id, chassis_fault, yaw_stop, armed, pending, zero_now, rc_session, rc_safe_seen;
        uint8_t usb_ready, rc_enabled, yaw_stab, bmi_inited, calibration, maneuver, heading_lock, drive_active;
    } system;
    struct {
        float lin_acc[3], horizontal[2], quat[4], roll_deg, pitch_deg;
        uint32_t rx_bytes;
    } hi91;
    struct {
        float accel_g[3], gyro_dps[3], pitch_rate, roll_rate, pitch_acc, fused_yaw, fused_rate;
        uint16_t cal;
        uint8_t acc_id, gyro_id;
    } attitude;
    struct {
        uint32_t radar_rx, radar_rejects, radar_tx83, radar_tx84, vis_overflow;
        float vis_yaw_ff, vis_pitch_ff;
        uint32_t rc_last_error, rc_restarts;
        uint16_t rc_age_ms, rc_rx_size, vis_bad, vis_age_ms;
        uint8_t vis_seq, vis_crc_ok, vis_active, radar_robot_mode;
    } links;
    struct {
        float radar_vx, radar_vy, radar_wz, radar_patrol;
        float imu_forward, imu_right, yaw_integral, yaw_world_integral;
        uint32_t imu_baud, imu_hz;
        uint16_t imu_age_ms, bmi_age_ms;
        uint8_t imu_config, nav_gear, indep_spin, world_rate_valid;
    } nav;
    struct {
        float ramp, integral[2];
        uint32_t tx_errors, ready_since_ms;
        uint8_t fault, enabled, spinning, ready, interlock, feed_fault, feed_tail, feed_online;
        float configured_rpm, ready_ratio;
        uint32_t ready_hold_ms;
        int32_t feed_goal;
        uint32_t feed_unstable_ms;
    } mechanism;
    struct {
        float wheel_kp, wheel_ki, wheel_kd, wheel_ff_current, wheel_max_current;
        float heading_kp, heading_kd, spintop_lead_s, max_wheel_rpm, max_translate_rpm;
        float spintop_base_rpm, spintop_target_rads;
    } tuning;
    struct {
        float wheel_mit_kp, wheel_mit_kd, yaw_mit_kd, imu_yaw_kp, imu_yaw_ki, imu_yaw_kd;
        float yaw_world_kp, yaw_chassis_ff_gain, yaw_inertia, yaw_friction, yaw_viscous, yaw_sign;
    } gains;
    struct {
        float pitch_kp, pitch_vel_kp, pitch_vel_ki, pitch_imax, pitch_mit_kd, pitch_limit;
        float pitch_gravity, pitch_phase, pitch_inertia, pitch_friction, pitch_viscous, pitch_zero;
    } axis;
} v4_details_t;

typedef struct {
    uint16_t magic;
    uint8_t version;
    uint16_t size;
    uint32_t seq, tick_ms;
    uint8_t topic;
    uint8_t payload[V4_DETAIL_BYTES];
    uint16_t crc16;
} v4_detail_frame_t;
#pragma pack(pop)

static_assert(sizeof(v4_detail_frame_t) == 64U, "detail frame size");
static_assert(sizeof(v4_details_t) == V4_TOPIC_COUNT * V4_DETAIL_BYTES, "topic size");
static_assert(offsetof(v4_details_t, yaw) == V4_YAW * V4_DETAIL_BYTES, "yaw topic");
static_assert(offsetof(v4_details_t, friction) == V4_FRICTION * V4_DETAIL_BYTES, "friction topic");
static_assert(offsetof(v4_details_t, system) == V4_SYSTEM * V4_DETAIL_BYTES, "system topic");
static_assert(offsetof(v4_details_t, links) == V4_LINKS * V4_DETAIL_BYTES, "links topic");
static_assert(offsetof(v4_details_t, axis) == V4_AXIS * V4_DETAIL_BYTES, "axis topic");

extern v4_details_t g_v4_details;

static inline unsigned v4_detail_batch(uint32_t period_ms)
{
    if (period_ms <= 5U) { return 1U; }
    return period_ms >= 8U ? V4_DETAIL_MAX_BATCH : period_ms - 4U;
}

static inline uint16_t feedback_age_ms(uint32_t now, uint32_t last, int seen)
{
    if (!seen) { return V4_AGE_UNKNOWN; }
    uint32_t age = now - last;
    return age >= V4_AGE_UNKNOWN ? V4_AGE_UNKNOWN - 1U : (uint16_t)age;
}

#endif
