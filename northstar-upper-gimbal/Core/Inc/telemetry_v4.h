#ifndef MC02_TELEMETRY_V4_H
#define MC02_TELEMETRY_V4_H

#include <assert.h>
#include <stddef.h>
#include <stdint.h>

#define AUTOTUNE_MAGIC           0x5AA5U
#define AUTOTUNE_VERSION_V4      4U
#define AUTOTUNE_FRAME_SIZE_V4   372U
#define V4_DIAG_MAGIC            0x324DU
#define V4_DIAG_VERSION          1U
#define V4_AGE_UNKNOWN           UINT16_MAX

#pragma pack(push, 1)
typedef struct {
    uint16_t diag_magic;
    uint8_t  diag_version, chassis_state, mode_full, yaw_phase;
    uint8_t  pitch_online, pitch_phase, pitch_state;
    uint8_t  radar_mode, radar_flags, stop_ok;
    uint16_t radar_faults;
    uint8_t  radar_seq, radar_ttl_ms;
    uint16_t radar_age_ms, yaw_age_ms, pitch_age_ms;
    int16_t  pitch_min_cdeg, pitch_max_cdeg;
    float    yaw_ref_rads, yaw_cmd_nm;
    float    pitch_ref_rads, pitch_vel_rads, pitch_torque_nm;
    float    yaw_motion_ff_nm, pitch_motion_ff_nm, pitch_gravity_nm;
    float    yaw_accel_ref, pitch_accel_ref;
} v4_diagnostics_t;

typedef struct {
    float    target_wheel_rpm;
    float    actual_wheel_rpm;
    int16_t  rotor_rpm;
    int16_t  cmd_current;
    int16_t  torque_current;
    uint16_t angle;
    uint8_t  temp;
    uint8_t  online;
} v4_wheel_t;

typedef struct {
    uint16_t   magic;
    uint8_t    ver;
    uint16_t   size;
    uint32_t   seq;
    uint32_t   tick_ms;
    v4_wheel_t wheels[4];
    float      gx, gy, gz, ax, ay, az, yaw_deg, yaw_rate_dps, imu_temp;
    uint32_t   imu_samples, imu_errors;
    uint8_t    imu_online, imu_cal;
    float      yaw_rel_rad, yaw_pos_rad, yaw_vel_rads, yaw_torque_nm;
    float      yaw_target_rad, yaw_trate, yaw_rrate, yaw_world_rad;
    uint32_t   mos_temp, coil_temp, fault_mask, motor_state;
    uint8_t    ctrl_state, yaw_enabled, yaw_online, pos_valid;
    int16_t    rc_ch[5];
    uint32_t   rc_frames, rc_inv, rc_uerr;
    uint8_t    rc_sw0, rc_sw1, rc_online;
    float      forward_mps, right_mps, x_m, y_m, chassis_heading_rad, distance_m;
    float      speed_scale, heading_error_deg, heading_correction_rpm;
    uint32_t   active_mask, chassis_mode;
    v4_diagnostics_t diag;
    float      world_pitch_rad, enc_pitch_rad, target_pitch_rad, world_roll_rad;
    float      vis_yaw, vis_pitch, vis_dist;
    uint32_t   vis_rx, vis_tx;
    int16_t    pitch_cmd;
    uint16_t   vis_crc, report_rate_hz, rx_cmd_count, last_rx_seq, rx_crc_errors;
    uint8_t    vis_on, vis_trk, vis_act, robot_mode;
    uint16_t   crc16;
} v4_telemetry_frame_t;
#pragma pack(pop)

static_assert(sizeof(v4_diagnostics_t) == 66U, "diag length");
static_assert(offsetof(v4_telemetry_frame_t, diag) == 252U, "diag offset");

static_assert(sizeof(v4_telemetry_frame_t) == AUTOTUNE_FRAME_SIZE_V4, "V4 frame must be 372 bytes");
static_assert(offsetof(v4_telemetry_frame_t, wheels) == 13U, "wheels offset");
static_assert(offsetof(v4_telemetry_frame_t, gx) == 85U, "imu offset");
static_assert(offsetof(v4_telemetry_frame_t, yaw_rel_rad) == 131U, "yaw offset");
static_assert(offsetof(v4_telemetry_frame_t, rc_ch) == 183U, "rc offset");
static_assert(offsetof(v4_telemetry_frame_t, forward_mps) == 208U, "odom offset");
static_assert(offsetof(v4_telemetry_frame_t, world_pitch_rad) == 318U, "extv4 offset");
static_assert(offsetof(v4_telemetry_frame_t, crc16) == 370U, "crc16 offset");

static inline uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len)
{
    static const uint16_t nibble[16] = {
        0x0000U, 0x1081U, 0x2102U, 0x3183U, 0x4204U, 0x5285U, 0x6306U, 0x7387U,
        0x8408U, 0x9489U, 0xA50AU, 0xB58BU, 0xC60CU, 0xD68DU, 0xE70EU, 0xF78FU
    };
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i];
        crc = (uint16_t)((crc >> 4) ^ nibble[crc & 15U]);
        crc = (uint16_t)((crc >> 4) ^ nibble[crc & 15U]);
    }
    return crc;
}

#endif
