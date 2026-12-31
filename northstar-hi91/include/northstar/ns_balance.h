#ifndef NORTHSTAR_NS_BALANCE_H_
#define NORTHSTAR_NS_BALANCE_H_

#include "northstar/ns_diag.h"
#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sequential commissioning modes for fixed-leg-height stationary balance:
 *   0 = PREVIEW     : Active passive-poll (0xFD to J3..J6, 0 A to W1/W2); live telemetry & preview cmds
 *   1 = AXIS_VERIFY : Single-axis low-torque/current direction test with auto-timeout
 *   2 = HIP_HOLD    : 4-hip fixed-height MIT position-PD hold with smooth ramp; wheels 0 A
 *   3 = BALANCE     : 4-hip fixed-height hold + 2-wheel LQR upright stationary balance
 */
typedef enum {
    NS_RUN_MODE_PREVIEW     = 0,
    NS_RUN_MODE_AXIS_VERIFY = 1,
    NS_RUN_MODE_HIP_HOLD    = 2,
    NS_RUN_MODE_BALANCE     = 3
} ns_run_mode_t;

/* Minimal hard-safety lock reasons (only real physical faults/limits). */
enum {
    NS_LOCK_NONE           = 0U,
    NS_LOCK_USER_DISARMED  = (1U << 0),
    NS_LOCK_IMU_STALE      = (1U << 1),
    NS_LOCK_WHEEL_STALE    = (1U << 2),
    NS_LOCK_HIP_STALE      = (1U << 3),
    NS_LOCK_MOTOR_FAULT    = (1U << 4),
    NS_LOCK_TILT_EXCEEDED  = (1U << 5),
    NS_LOCK_OVERTEMP       = (1U << 6),
    NS_LOCK_OVERSPEED      = (1U << 7),
    NS_LOCK_FAULT_LATCHED  = (1U << 8),
    NS_LOCK_START_STALLED  = (1U << 9),
    NS_LOCK_HIP_DISABLED   = (1U << 10)
};

typedef struct {
    bool     valid;
    uint64_t timestamp_us;
    double   pitch_rad;        /* Forward nose-down positive (+X) */
    double   pitch_rate_rad_s; /* rad/s, matching pitch_rad sign */
    double   roll_rad;
    double   yaw_rate_rad_s;
} ns_imu_sample_t;

typedef struct {
    /* 2026-12-22 bench-calibrated defaults (live-tunable via SWD/UART without reflashing) */
    double hip_zero_320_rad[4];    /* J3..J6 raw rad at A320 coplanar reference */
    int8_t hip_fb_sign[4];         /* +1, +1, -1, -1 (URDF +Y model angle sign) */
    int8_t hip_cmd_sign[4];        /* +1, +1, -1, -1 */
    int8_t wheel_fb_sign[2];       /* W1=-1, W2=+1 (forward +X) */
    int8_t wheel_cmd_sign[2];      /* W1=-1, W2=+1 */

    double wheel_gear_ratio;       /* 268.0 / 17.0 = 15.764706 */
    double wheel_radius_m;         /* 0.050 m */
    double wheel_kt_nm_per_a;      /* 0.24628 Nm/A per wheel */

    /* Fixed standing pose in software angle relative to A320 (deg):
     * Front hips (J3, J5) & rear hips (J4, J6) target for ~180-200 mm upright stance.
     * Tunable live; ramp starts smoothly from current measured angle.
     */
    double hip_stand_target_sw_deg[4];
    double hip_kp;                 /* MIT Kp (N*m/rad), conservative default 25.0 */
    double hip_kd;                 /* MIT Kd (N*m*s/rad), conservative default 1.5 */
    double hip_max_torque_nm;      /* Legacy bench setting, not an MIT internal torque limit */
    uint32_t hip_ramp_ms;          /* Smooth transition duration (default 1200 ms) */
    bool     use_payload_trim;     /* Manual zero overrides this profile. Use the existing alignment gap. */

    /* Linearized 2-wheel stationary balance LQR per-wheel gains (derived from M=14.85kg, L=0.22m) */
    double lqr_k_theta_nm_per_rad;   /* 14.95 */
    double lqr_k_dtheta_nm_per_rads; /*  2.92 */
    double lqr_k_vel_nm_per_mps;     /*  2.49 */
    double lqr_k_pos_nm_per_m;       /*  1.22 */
    double yaw_damping_nm_per_rads;  /*  0.35 */
    double pitch_zero_trim_rad;      /* IMU reference also used by the original tilt checks */
    double wheel_max_current_a;      /* Soft clamp (default 10.0 A; C620 continuous 20 A) */

    /* Single-axis direction test pulse limits */
    double   axis_test_wheel_amps;   /* Default 1.5 A */
    double   axis_test_hip_torque_nm;/* Default 1.8 Nm */
    uint32_t axis_test_duration_ms;  /* Default 400 ms */

    /* Minimal hard safety limits */
    double   max_tilt_deg;           /* Default 35.0 deg */
    uint32_t imu_timeout_ms;         /* Default 30 ms */
    uint32_t wheel_timeout_ms;       /* Default 30 ms */
    uint32_t hip_timeout_ms;         /* Default 60 ms */
    int16_t  hip_overtemp_c;         /* Default 95 C */
    int16_t  wheel_overtemp_c;       /* Default 115 C */
} ns_balance_params_t;

typedef struct {
    ns_run_mode_t   requested_mode;
    uint16_t        ch5_raw;        /* CRSF channel, zero if unavailable */
    ns_channel_id_t axis_verify_channel;
    int8_t          axis_verify_dir; /* +1 or -1 */
    double          cmd_vel_mps;     /* CH2 forward/back target velocity (m/s) */
    double          cmd_yaw_rads;    /* CH1 yaw rate target (rad/s, +CCW / -CW) */
    double          cmd_leg_u;       /* CH7 leg height [0.0=140mm low .. 1.0=230mm high] */
} ns_balance_request_t;

typedef struct {
    ns_run_mode_t active_mode;
    uint32_t      lock_reason_mask;
    uint32_t      mode_elapsed_ms;

    /* Live state summary (always populated in Preview and active modes) */
    double        pitch_deg;
    double        pitch_rate_dps;
    double        wheel_vel_mps;
    double        wheel_pos_m;
    double        hip_meas_sw_deg[4];
    double        hip_target_sw_deg[4];
    double        hip_preview_raw_pos_rad[4];
    double        hip_cmd_kp[4];
    double        hip_cmd_kd[4];
    double        hip_cmd_tff_nm[4];
    bool          hip_should_enable[4];

    /* Wheel preview vs actual output command (in motor Amps, signed in chassis forward frame) */
    double        wheel_preview_amps[2];
    double        wheel_out_amps[2];
    int16_t       wheel_c620_raw_cmd[2];
    int16_t       hold_assist_mnm;  /* Per wheel, before final current limit */
} ns_balance_output_t;

typedef struct {
    ns_run_mode_t active_mode;
    int16_t       leg_rate_e5;    /* Normalized extension per second, scaled by 1e5 */
    uint16_t      rear_release_ms;
    uint64_t      mode_enter_us;
    uint64_t      last_step_us;
    double        wheel_pos_m;
    double        vel_ref_mps;
    double        leg_u_filt;
    double        wheel_vel_filt_mps;
    double        pitch_rate_filt_rads;
    double        online_trim_rad;
    double        still_time_s;
    double        sat_time_s;
    bool          fault_latched;
    uint16_t      hold_ramp_ms;
    uint32_t      latched_mask;
    double        hip_ramp_start_sw_deg[4];
    bool          hip_ramp_latched;
    bool          rear_low_start;
    uint16_t      rear_ready_ms;
    uint16_t      stop_left_ms;
    uint16_t      stop_still_ms;
    bool          watch_rear_rest;
    bool          rear_retry;
    bool          ch5_consumed;
    uint16_t      retry_still_ms;
    uint16_t      retry_blend_ms;
    uint16_t      start_stall_ms;
    double        last_hold_target_deg[4];
    bool          monitor_launch;
} ns_balance_state_t;

void ns_balance_params_init_default(ns_balance_params_t *p);
void ns_balance_state_init(ns_balance_state_t *st);

/* Step the 4-mode state machine & compute both preview and live actuator commands. */
void ns_balance_step(ns_balance_state_t         *st,
                     const ns_balance_params_t  *params,
                     const ns_vehicle_config_t  *cfg,
                     const ns_diag_context_t    *diag,
                     const ns_imu_sample_t      *imu,
                     const ns_balance_request_t *req,
                     uint64_t                    now_us,
                     ns_balance_output_t        *out);

const char *ns_run_mode_str(ns_run_mode_t m);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_BALANCE_H_ */
