#ifndef NORTHSTAR_NS_VMC_LQR_H_
#define NORTHSTAR_NS_VMC_LQR_H_

#include "northstar/ns_balance.h"
#include "northstar/ns_vmc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Stage-1 Mature Wheel-Leg Controller:
 *   - 5 clean states: PREVIEW / HIP_HOLD / STAND_UP / BALANCE / FAULT_LATCHED
 *   - Exact coaxial VMC kinematics & Jacobian J^T per leg
 *   - 2x6 Coupled LQR [theta, dtheta, x, dx, phi, dphi]^T -> [Tw, Tp]^T with K(L0) polynomials
 *   - Hip-assisted STAND_UP (positive rear pre-sweep + Tp body lift + hard wheel speed guard)
 *   - Bilateral anti-split PD + Roll leveling force distribution (ready for Stage-2 WBC / unequal legs)
 *   - 2-state Kalman velocity estimator fusing wheel speed + body forward acceleration
 */
typedef enum {
    NS_VMC_MODE_PREVIEW       = 0,
    NS_VMC_MODE_HIP_HOLD      = 1,
    NS_VMC_MODE_STAND_UP      = 2,
    NS_VMC_MODE_BALANCE       = 3,
    NS_VMC_MODE_FAULT_LATCHED = 4
} ns_vmc_mode_t;

typedef struct {
    bool     valid;
    uint64_t timestamp_us;
    double   pitch_rad;        /* Forward nose-down positive */
    double   pitch_rate_rad_s; /* World Euler pitch rate */
    double   roll_rad;         /* Left-up / right-down positive */
    double   roll_rate_rad_s;  /* World Euler roll rate */
    double   yaw_rad;          /* Continuous quaternion yaw (rad, + = CCW) */
    double   yaw_rate_rad_s;   /* World Euler yaw rate */
    double   accel_fwd_mps2;   /* Gravity-compensated body forward linear acceleration (+X) */
} ns_vmc_imu_t;

typedef struct {
    /* Calibrated 2026-12-22 hardware parameters */
    double hip_zero_320_rad[4];
    int8_t hip_fb_sign[4];
    int8_t hip_cmd_sign[4];
    int8_t wheel_fb_sign[2];
    int8_t wheel_cmd_sign[2];
    double wheel_gear_ratio;
    double wheel_radius_m;
    double wheel_kt_nm_per_a;
    double track_width_m;

    /* Loaded chassis physical & equilibrium parameters (2026-12-30 payload verified) */
    double sprung_mass_kg;     /* ~13.6 kg effective (matched to 142mm F0=65-67 N/leg @VL) */
    double com_back_offset_m;  /* 0.017062 m (7 deg rear sweep at 140 mm) */
    double pitch_zero_rad;     /* -0.005 rad IMU static offset */
    double roll_zero_rad;      /* -0.007 rad (-0.4 deg) IMU static roll offset */
    bool   use_payload_trim;   /* Dec 30 +2.70..+4.20 deg gimbal+feeder CoM trim */

    /* Leg length range & VMC spring-damper */
    double leg_len_min_m;      /* 0.140 m */
    double leg_len_max_m;      /* 0.280 m (safe below 0.320 m singularity) */
    double leg_kp_n_per_m;     /* Axial virtual spring (N/m) */
    double leg_kd_ns_per_m;    /* Axial virtual damper (N*s/m) */

    /* Bilateral coordination (Stage 2 unequal legs, Roll WBC & anti-split) */
    double split_kp_nm_per_rad;
    double split_kd_nms_per_rad;
    double roll_kp_n_per_rad;
    double roll_kd_ns_per_rad;
    double roll_ref_max_rad;       /* Max commanded S2 unequal-leg roll tilt (rad) */
    double wbc_centrifugal_gain;   /* Centrifugal anti-roll feedforward scale (0..1) */
    double yaw_kp_nm_per_rads;
    double wheel_sync_nm_per_mps;

    /* Stage 3 Spin-Top parameters */
    double spin_rate_rads;         /* Target spin-top yaw rate (rad/s) */
    double spin_max_leg_m;         /* Auto leg-height cap during spin-top (m) */
    double spin_max_vel_mps;       /* Max translation speed during spin-top (m/s) */

    /* MIT internal damping in VMC torque mode & position hold in HIP_HOLD */
    double vmc_hip_kd;         /* Small motor-internal Kd (e.g. 1.0) for smooth damping */
    double hold_hip_kp;        /* Position-hold Kp in HIP_HOLD */
    double hold_hip_kd;        /* Position-hold Kd in HIP_HOLD */

    /* Safety limits */
    double   wheel_max_amps;         /* 6.5 A normal */
    double   standup_wheel_max_amps; /* 5.5 A during STAND_UP */
    double   standup_max_vel_mps;    /* 0.45 m/s hard velocity guard during STAND_UP */
    double   hip_max_torque_nm;      /* 16.0 Nm per hip soft safety clamp */
    double   max_tilt_deg;           /* 24.0 deg pitch/roll hard fault latch */
    double   max_wheel_vel_mps;      /* 2.20 m/s overspeed latch */
    int32_t  max_rotor_rpm;          /* 7000 rpm overspeed latch */
    uint32_t imu_timeout_ms;
    uint32_t wheel_timeout_ms;
    uint32_t hip_timeout_ms;
    int16_t  hip_overtemp_c;
    int16_t  wheel_overtemp_c;
} ns_vmc_params_t;

typedef struct {
    bool   arm_ch11_high;      /* CH11 master arm */
    bool   engage_ch5_high;    /* CH5 wheel engage */
    bool   rc_fresh;           /* CRSF 0x16 fresh AND LQ > 0 */
    bool   spin_top_enable;    /* Stage 3: CH12 spin-top toggle */
    bool   boost_enable;       /* CH6: 15-deg slope climb & 2.0 m/s sprint boost */
    bool   combat_aux_enable;  /* CH10: 185mm combat-height lock / variable-speed spin dodge */
    double cmd_vel_mps;        /* CH2 forward/back (gimbal X when yaw_rel != 0) */
    double cmd_strafe_mps;     /* Gimbal-frame lateral velocity for spin-top projection */
    double cmd_yaw_rads;       /* CH1 yaw rate (used when spin_top_enable == false) */
    double cmd_leg_l_m;        /* Left target leg length (m) */
    double cmd_leg_r_m;        /* Right target leg length (m) */
    double cmd_roll_ref_rad;   /* Stage 2: S2 (CH8) commanded unequal-leg roll angle */
    double gimbal_yaw_rel_rad; /* Stage 3: gimbal Yaw relative to chassis (from RS485) */
    double power_limit_scale;  /* Referee buffer power scale (0.35..1.0; <=0 -> 1.0) */
} ns_vmc_request_t;

typedef struct {
    ns_vmc_mode_t mode;
    uint32_t      lock_mask;
    uint32_t      mode_elapsed_ms;
    bool          spin_active;

    ns_vmc_leg_t  leg_l;
    ns_vmc_leg_t  leg_r;
    double        theta_world_deg;
    double        pitch_err_deg;
    double        roll_deg;
    double        roll_ref_deg;
    double        vel_est_mps;
    double        pos_m;
    double        posFeedbackM;     /* 实际参与控制的前后位置误差，含制动交接 */
    double        holdSpeedMps;     /* 驻车慢速阻尼附加量 */
    double        pitchFb;          /* 俯仰反馈支路实际使用的角速度 */
    double        legGyro;          /* 用于把相对腿摆速换算到地面坐标的角速度 */
    double        tpFeedback;       /* 两侧虚拟髋力矩反馈的均值 */
    double        leg_ref_l_m;
    double        leg_ref_r_m;
    double        fn_left_n;
    double        fn_right_n;
    double        wbc_df_roll_n;
    bool          off_ground;

    double        tw_nm[2];           /* Commanded wheel torque (L, R) */
    double        tp_nm[2];           /* Commanded virtual hip pitch torque (L, R) */
    double        f0_n[2];            /* Commanded axial leg force (L, R) */

    /* Actuator outputs */
    bool          hip_enable[4];
    double        hip_p_des_raw[4];
    double        hip_kp[4];
    double        hip_kd[4];
    double        hip_tff_nm[4];
    double        wheel_out_amps[2];
    int16_t       wheel_c620_raw[2];
} ns_vmc_output_t;

typedef struct {
    ns_vmc_mode_t mode;
    uint64_t      mode_enter_us;
    uint64_t      last_step_us;
    bool          fault_latched;
    uint32_t      latched_mask;
    bool          ch5_low_seen;

    /* 2-state velocity Kalman filter [v, a_bias] */
    double        kf_v;
    double        kf_abias;
    double        kf_p00, kf_p01, kf_p11;

    /* Smooth references & state */
    double        vel_ref_mps;
    double        pos_m;
    double        leg_ref_l_m;
    double        leg_ref_r_m;
    double        roll_ref_rad;          /* Stage 2 slewed roll target */
    double        spin_yaw_ref_rads;     /* Stage 3 slewed spin-top yaw rate */
    double        standup_rear_bias_rad; /* Legacy bias field */
    double        standup_ok_s;
    double        standup_phase_s;
    int8_t        standup_lean_sign;     /* -1 = rear lean, +1 = front lean */
    uint8_t       standup_subphase;      /* 0 = TUCK (joint sweep), 1 = LIFT (hip pitch-up) */
    double        sat_time_s;
    double        online_trim_rad;
    double        com_offset_trim_m;     /* Learned horizontal CoM offset trim (m) keeping phi flat */
    double        still_time_s;
    double        hold_start_sw_rad[4];
    bool          hold_ramp_latched;
    double        dphi_filt;
    double        dtheta_filt;
    double        dtheta_l_filt;
    double        dtheta_r_filt;
    double        v_diff_filt;           /* Filtered (v_r - v_l) to kill wheel-sync jitter */
    double        a_fwd_filt;            /* Filtered forward accel for smooth velocity KF */
    double        yaw_ref_rad;           /* 10-state WBR heading reference */
    bool          yaw_ref_valid;
    double        spin_var_phase_s;      /* Variable-speed spin + wave leg dodge timer */

    /* 俯仰角速度原有的 7.7 Hz 陷波状态 */
    double        notch_z1;
    double        notch_z2;
    double        notch_warm_s;

    /* Dedicated DRIVE -> BRAKE -> HOLD state machine (crisp stop, zero reversal) */
    bool          drive_was_active;
    bool          braking;
    bool          hold_active;
    double        brake_elapsed_s;
    double        brake_quiet_s;
    double        brake_pos_ff;
    double        hold_blend;
    double        turnTimeS;
    double        holdSlowMps;

    /* Protected Spin-Top & SPIN_EXIT sequencing */
    double        spin_yaw_zero_rad;     /* Quaternion yaw captured at Spin-Top entry */
    bool          spin_was_active;       /* Detects Spin-Top entry/exit edges */
    bool          spin_exiting;          /* True while decelerating yaw after Spin-Top off */
    double        spin_exit_s;
    double        yaw_quiet_s;
    double        roll_guard_blend;      /* 0 = spin roll guard, 1 = normal roll (300 ms blend) */
} ns_vmc_state_t;

void ns_vmc_params_init_default(ns_vmc_params_t *p);
void ns_vmc_state_init(ns_vmc_state_t *st);

/* Evaluate 2x6 common-mode LQR gain matrix K(L0) (used during STAND_UP lift). */
void ns_vmc_eval_lqr_k(double L0_m, double K_out[2][6]);

/* Evaluate 2026 10-state 4-input Whole-Body LQR gain matrix K(L0):
 *   x10 = [s, ds, yaw, dyaw, thL, dthL, thR, dthR, phi, dphi]^T
 *   u4  = [TwL, TwR, TpL, TpR]^T */
void ns_vmc_eval_wbr10_k(double L0_l_m, double L0_r_m, double K_out[4][10]);

/* Step the Stage-1 VMC + 6-state coupled LQR controller at 500 Hz. */
void ns_vmc_lqr_step(ns_vmc_state_t          *st,
                     const ns_vmc_params_t   *p,
                     const ns_diag_context_t *diag,
                     const ns_vmc_imu_t      *imu,
                     const ns_vmc_request_t  *req,
                     uint64_t                 now_us,
                     ns_vmc_output_t         *out);

const char *ns_vmc_mode_str(ns_vmc_mode_t m);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_VMC_LQR_H_ */
