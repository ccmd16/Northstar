#ifndef STM32_PLAY_AUTOTUNE_BRIDGE_H
#define STM32_PLAY_AUTOTUNE_BRIDGE_H

#include "main.h"
#include "rc_dbus.h"
#include "robot_mode.h"
#include "telemetry_v4.h"
#include "telemetry_details.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AUTOTUNE_SWD_MAGIC       0x5AA5BEEFUL

enum {
    AT_MANEUVER_STOP              = 0U,
    AT_MANEUVER_STRAIGHT_ROUNDTRIP = 1U,
    AT_MANEUVER_TURN_ROUNDTRIP    = 2U,
    AT_MANEUVER_SPINTOP_ROUNDTRIP = 3U,
    AT_MANEUVER_PULSE             = 4U,
    AT_MANEUVER_STRAFE_ROUNDTRIP  = 5U,
};

#pragma pack(push, 1)
typedef struct {
    /* 1. Middle Layer: 4x M3508 Velocity PID */
    float wheel_kp;
    float wheel_ki;
    float wheel_kd;
    float wheel_ff_current;
    float wheel_max_current;
    /* 2. Gimbal Yaw IMU Stabilization */
    float imu_yaw_kp;
    float imu_yaw_ki;
    float imu_yaw_kd;
    /*底盘航向PD与自转相位超前*/
    float heading_kp;
    float heading_kd;
    float spintop_lead_s;
    /* 4. Dynamic Speed & Spin Allocation */
    float max_wheel_rpm;
    float max_translate_rpm;
    float spintop_base_rpm;
    float spintop_target_rads;
    /* 5. Bottom Layer: Inner M3508 Software MIT & Damiao Hardware MIT */
    float wheel_mit_kp;
    float wheel_mit_kd;
    float reserved;
    float yaw_mit_kd;
} autotune_params_t;

_Static_assert(sizeof(autotune_params_t) == 76U, "autotune_params_t must be 76 bytes");
_Static_assert(offsetof(autotune_params_t, heading_kp) == 32U, "heading_kp offset");
_Static_assert(offsetof(autotune_params_t, heading_kd) == 36U, "heading_kd offset");
_Static_assert(offsetof(autotune_params_t, yaw_mit_kd) == 72U, "yaw_mit_kd offset");

typedef struct {
    uint8_t  maneuver_type;
    uint8_t  spintop;
    uint16_t leg_ms;
    float    vx_norm;
    float    vy_norm;
    float    wz_norm;
    float    fence_m;
} autotune_maneuver_req_t;

_Static_assert(sizeof(autotune_maneuver_req_t) == 20U, "autotune_maneuver_req_t must be 20 bytes");

/* 不停核调参邮箱 */
typedef struct {
    volatile uint32_t magic;
    volatile uint32_t seq;
    volatile uint32_t ack_seq;
    volatile uint32_t cmd_id;
    uint8_t           tune_payload[76];
    uint8_t           maneuver_payload[20];
} autotune_swd_mailbox_t;
#pragma pack(pop)

_Static_assert(offsetof(autotune_swd_mailbox_t, magic) == 0U, "mbx magic");
_Static_assert(offsetof(autotune_swd_mailbox_t, seq) == 4U, "mbx seq");
_Static_assert(offsetof(autotune_swd_mailbox_t, ack_seq) == 8U, "mbx ack_seq");
_Static_assert(offsetof(autotune_swd_mailbox_t, cmd_id) == 12U, "mbx cmd_id");
_Static_assert(offsetof(autotune_swd_mailbox_t, tune_payload) == 16U, "mbx tune_payload");
_Static_assert(offsetof(autotune_swd_mailbox_t, maneuver_payload) == 92U, "mbx maneuver_payload");

typedef struct {
    int   active;         /* 1 = maneuver running (drive chassis + yaw) */
    int   braking;        /* 1 = active zero-speed braking phase */
    int   spintop;        /* 1 = spintop mode active (robot_mode = 2) */
    float vx_world_rpm;   /* Desired world-frame forward rotor RPM along locked yaw */
    float vy_world_rpm;   /* Desired world-frame right rotor RPM along locked yaw */
    float wz_rpm;         /* Desired chassis turn rotor RPM (CCW positive) */
    float target_world_yaw_rad;
} autotune_cmd_out_t;

typedef struct {
    uint32_t now_ms;
    float    wheel_target_rotor_rpm[4];
    int16_t  wheel_actual_rotor_rpm[4];
    int16_t  wheel_cmd_current[4];
    int16_t  wheel_torque_current[4];
    uint16_t wheel_angle[4];
    uint8_t  wheel_temp[4];
    uint8_t  wheel_online[4];

    uint8_t  imu_online;
    uint8_t  imu_cal;
    float    imu_gyro_dps[3];
    float    imu_accel_mps2[3];
    float    imu_yaw_deg;
    float    imu_yaw_rate_dps;
    float    imu_temp;
    uint32_t imu_samples;
    uint32_t imu_errors;

    uint8_t  yaw_online;
    uint8_t  yaw_enabled;
    uint32_t yaw_motor_state;
    float    yaw_rel_rad;
    float    yaw_vel_rads;
    float    yaw_torque_nm;
    float    yaw_target_rad;
    float    yaw_world_rad;
    uint8_t  chassis_state, mode_full, yaw_phase, yaw_status_seen;
    uint32_t yaw_status_ms;
    float    yaw_ref_rads, yaw_cmd_nm;
    float    yaw_world_ref, speed_scale;
    uint8_t  yaw_mos_temp, yaw_coil_temp;
    uint32_t yaw_fault_mask;
    const char *chassis_fault, *yaw_stop, *feed_fault;

    rc_dbus_state_t rc;
    float    forward_mps;
    float    right_mps;
    float    chassis_heading_rad;
    float    heading_error_deg;
    float    heading_correction_rpm;
    uint8_t  robot_mode_code; /* 0=safe, 1=normal, 2=spintop */

    float    world_pitch_rad;
    float    enc_pitch_rad;
    float    target_pitch_rad;
    float    world_roll_rad;
    int16_t  pitch_cmd;

    float    vis_yaw;
    float    vis_pitch;
    float    vis_dist;
    uint32_t vis_rx;
    uint32_t vis_tx;
    uint16_t vis_crc;
    uint8_t  vis_on;
    uint8_t  vis_trk;
    uint8_t  vis_act;
} autotune_telemetry_in_t;

extern volatile autotune_swd_mailbox_t g_dbg_mailbox;
extern autotune_params_t               g_autotune_params;
extern volatile uint8_t                g_autotune_params_dirty;

void Autotune_Init(void);
void Autotune_PollMailbox(uint32_t now_ms);
void Autotune_UpdateOdometry(float forward_mps, float right_mps, float chassis_heading_rad, float dt_s);
void Autotune_GetRadarOdometry(float *x_m, float *y_m);
void Autotune_StepManeuver(uint32_t now_ms,
                           float yaw_world_rad,
                           autotune_cmd_out_t *out);
void Autotune_Abort(void);
int  Autotune_IsActive(void);
int  Autotune_IsV4Due(const UART_HandleTypeDef *huart10, uint32_t now_ms);
void Autotune_MaybeSendV4(UART_HandleTypeDef *huart10, const autotune_telemetry_in_t *in);

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_AUTOTUNE_BRIDGE_H */
