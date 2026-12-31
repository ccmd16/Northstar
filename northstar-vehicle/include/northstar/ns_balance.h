#ifndef NORTHSTAR_NS_BALANCE_H_
#define NORTHSTAR_NS_BALANCE_H_

#include "northstar/ns_diag.h"
#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Common controller for MC02 and host replay. */
typedef enum {
    NS_RUN_MODE_PREVIEW = 0,
    NS_RUN_MODE_AXIS_VERIFY = 1,
    NS_RUN_MODE_HIP_HOLD = 2,
    NS_RUN_MODE_BALANCE = 3
} ns_run_mode_t;

/* Minimal hard-safety lock reasons (only real physical faults/limits). */
enum {
    NS_LOCK_NONE = 0U,
    NS_LOCK_USER_DISARMED = (1U << 0),
    NS_LOCK_IMU_STALE = (1U << 1),
    NS_LOCK_WHEEL_STALE = (1U << 2),
    NS_LOCK_HIP_STALE = (1U << 3),
    NS_LOCK_MOTOR_FAULT = (1U << 4),
    NS_LOCK_TILT_EXCEEDED = (1U << 5),
    NS_LOCK_OVERTEMP = (1U << 6),
    NS_LOCK_OVERSPEED = (1U << 7),
    NS_LOCK_FAULT_LATCHED = (1U << 8),
    NS_LOCK_HIP_ENABLE = (1U << 9),
    NS_LOCK_HIP_TRACK = (1U << 10),
    NS_LOCK_HIP_OVERLOAD = (1U << 11),
    NS_LOCK_CAN_TX = (1U << 12),
    NS_LOCK_SATURATION = (1U << 13),
    NS_LOCK_INVALID = (1U << 14),
    NS_LOCK_CONTROL_GAP = (1U << 15)
};

/* These are transient reasons to refuse a rising wheel request, not latched motor faults. */
enum {
    NS_WAIT_ENABLE = 1U,
    NS_WAIT_RAMP = 2U,
    NS_WAIT_TRACK = 4U,
    NS_WAIT_POSE = 8U,
    NS_WAIT_STICKS = 16U,
    NS_WAIT_CH5 = 32U,
    NS_WAIT_FEEDBACK = 64U
};

typedef struct {
    bool valid;
    uint64_t timestamp_us;
    double pitch_rad;        /* Forward nose-down positive (+X) */
    double pitch_rate_rad_s; /* rad/s, matching pitch_rad sign */
    double roll_rad;
    double yaw_rate_rad_s;
} ns_imu_sample_t;

typedef struct {
    /* 2026-12-22 bench-calibrated defaults (live-tunable via SWD/UART without reflashing) */
    double hip_zero_320_rad[4]; /* J3..J6 raw rad at A320 coplanar reference */
    int8_t hip_fb_sign[4];      /* +1, +1, -1, -1 (URDF +Y model angle sign) */
    int8_t hip_cmd_sign[4];     /* +1, +1, -1, -1 */
    int8_t wheel_fb_sign[2];    /* W1=-1, W2=+1 (forward +X) */
    int8_t wheel_cmd_sign[2];   /* W1=-1, W2=+1 */

    double wheel_gear_ratio;  /* 268.0 / 17.0 = 15.764706 */
    double wheel_radius_m;    /* 0.050 m */
    double wheel_kt_nm_per_a; /* 0.24628 Nm/A per wheel */

    /* Low stance relative to the measured A320 zeros. Static gains are the live base. */
    double hip_stand_target_sw_deg[4];
    double hip_kp, hip_kd;
    double hip_max_torque_nm; /* Sampled MIT soft limit, not an ESC current setting */
    uint32_t hip_ramp_ms;
    double leg_rate_per_s; /* Normalized travel per second before smoothing */
    double track_m;
    double lqr_k_theta_nm_per_rad;
    double lqr_k_dtheta_nm_per_rads;
    double lqr_k_vel_nm_per_mps;
    double lqr_k_pos_nm_per_m;
    double yaw_damping_nm_per_rads;
    double pitch_zero_trim_rad;
    double wheel_max_current_a;

    /* Single-axis direction test pulse limits */
    double axis_test_wheel_amps;    /* Default 1.5 A */
    double axis_test_hip_torque_nm; /* Default 1.8 Nm */
    uint32_t axis_test_duration_ms; /* Default 400 ms */

    /* Minimal hard safety limits */
    double max_tilt_deg;       /* Default 22.0 deg */
    uint32_t imu_timeout_ms;   /* Default 30 ms */
    uint32_t wheel_timeout_ms; /* Default 30 ms */
    uint32_t hip_timeout_ms;   /* Default 60 ms */
    int16_t hip_overtemp_c;    /* Default 85 C */
    int16_t wheel_overtemp_c;  /* Default 100 C */
} ns_balance_params_t;

typedef struct {
    ns_run_mode_t requested_mode;
    ns_channel_id_t axis_verify_channel;
    int8_t axis_verify_dir; /* +1 or -1 */
    double cmd_vel_mps;     /* CH2 forward/back target velocity (m/s) */
    double cmd_yaw_rads;    /* CH1 yaw rate target (rad/s, +CCW / -CW) */
    bool reset_fault;       /* explicit fresh CH11 low only */
    double
        cmd_leg_u; /* CH7 leg height [0.0=140mm low .. 0.5=230mm .. 1.0=upper knot (~275mm, unverified)] */
} ns_balance_request_t;

typedef struct {
    ns_run_mode_t active_mode;
    uint32_t lock_reason_mask;
    uint32_t mode_elapsed_ms;

    /* Live state summary (always populated in Preview and active modes) */
    double pitch_deg;
    double pitch_rate_dps;
    double wheel_vel_mps;
    double wheel_pos_m;
    double hip_meas_sw_deg[4];
    double hip_target_sw_deg[4];
    double hip_preview_raw_pos_rad[4];
    double hip_cmd_kp[4];
    double hip_cmd_kd[4];
    double hip_cmd_tff_nm[4];
    bool hip_should_enable[4];
    bool hip_send_enable[4]; /* bounded 0xFC retries until fresh 0x1 */
    uint32_t wait_mask;
    uint8_t enabled_mask;
    uint8_t torque_limited_mask;
    double leg_u;
    double motion_mix;

    /* Wheel preview vs actual output command (in motor Amps, signed in chassis forward frame) */
    double wheel_preview_amps[2];
    double wheel_out_amps[2];
    int16_t wheel_c620_raw_cmd[2];
} ns_balance_output_t;

typedef struct {
    ns_run_mode_t active_mode;
    uint64_t mode_enter_us;
    uint64_t last_step_us;
    double wheel_pos_m;
    double vel_ref_mps;
    double leg_u_filt;
    double wheel_vel_filt_mps;
    double pitch_rate_filt_rads;
    double online_trim_rad;
    double still_time_s;
    double sat_time_s;
    bool fault_latched;
    uint32_t latched_mask;
    double hip_ramp_start_sw_deg[4];
    uint64_t hip_enter_us, hip_ramp_us, enable_retry_us;
    uint8_t ack_mask;
    bool hips_ready, wheel_rejected, axis_done;
    double settled_s, overload_s[4], tracking_s[4];
    double leg_slew_u, leg_rate, hip_ff, motion_mix;
    double yaw_ref_rads, vel_slew, yaw_slew;
} ns_balance_state_t;

/* No peripheral access. Only a new CH11 low after an inhibit can arm the RC path. */
typedef struct {
    uint16_t ch[16];
    uint32_t last_ch_ms, last_lq_ms;
    uint8_t lq;
    bool valid, lq_seen, arm_low_seen, wheel_low_seen;
} ns_balance_rc_t;

void ns_balance_remote(ns_balance_rc_t *rc, uint32_t now_ms, bool stop, ns_balance_request_t *req);
void ns_balance_force_stop(ns_balance_state_t *st, ns_balance_output_t *out, uint32_t reason);

void ns_balance_params_init_default(ns_balance_params_t *p);
void ns_balance_state_init(ns_balance_state_t *st);

/* Step the 4-mode state machine & compute both preview and live actuator commands. */
void ns_balance_step(ns_balance_state_t *st, const ns_balance_params_t *params,
                     const ns_vehicle_config_t *cfg, const ns_diag_context_t *diag,
                     const ns_imu_sample_t *imu, const ns_balance_request_t *req, uint64_t now_us,
                     ns_balance_output_t *out);

const char *ns_run_mode_str(ns_run_mode_t m);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_BALANCE_H_ */
