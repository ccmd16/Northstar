#ifndef NS_CHASSIS_H
#define NS_CHASSIS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Float SI interface. Axis order: L217, L117, Lwheel, R217, R117, Rwheel.
 * Joint zeros are CAD coordinates. +X forward, +Y left, +Z up.
 * Positive pitch about +Y is nose down. Positive yaw about +Z is left. */
enum { NS_AXES=6, NS_LEGS=4, NS_NX=14, NS_NODES=7 };
enum { NS_STOP=0, NS_BENCH=1, NS_BALANCE=2 };
enum { NS_SAFE=0, NS_READY=1, NS_HOLD=2, NS_RUN=3, NS_FAULT=4 };
enum {
    NS_F_CONFIG=1u, NS_F_TIME=2u, NS_F_RC=4u, NS_F_IMU=8u,
    NS_F_MOTOR=16u, NS_F_VOLTAGE=32u, NS_F_TILT=64u, NS_F_SPEED=128u,
    NS_F_WORKSPACE=256u, NS_F_NUMERIC=512u, NS_F_CONTACT=1024u,
    NS_F_THERMAL=2048u, NS_F_MODE=4096u, NS_F_OVERLOAD=8192u,
    NS_F_TRACKING=131072u
};

typedef struct {
    float length, angle, delta, carrier_slope, length_slope, angle_slope;
    float mass_height; /* estimated mass * equilibrium CoM height, kg m */
    float ground_q[4], bench_q[4], ground_ff[6], bench_ff[6], gain[6][14];
} NsNode;

typedef struct {
    float dt, radius, track, joint_limit, wheel_limit;
    float max_velocity, max_yaw, height_rate, stop_v, start_v;
    float max_tilt, max_temp, max_joint_rate, max_wheel_rate;
    float tracking_limit, tracking_timeout;
    /* Optional parallel extension VMC in ground mode only. SI units.
       All zero selects the original LQR exactly. */
    float vmc_stiffness, vmc_damping, vmc_force_limit;
    float turn_fraction, turn_limit_n;
    NsNode nodes[NS_NODES];
} NsConfig;

typedef struct {
    /* Inputs represent one aligned snapshot. Freshness and checks are mandatory. */
    float pitch, roll, pitch_rate, yaw_rate, voltage, peak_temperature;
    float hip_q[4], hip_rate[4], wheel_rate[2];
    float velocity_cmd, yaw_cmd, length_cmd, dt;
    uint32_t mode, fresh_rc, fresh_imu, feedback_mask, fault_mask;
    uint32_t supported, safety_ok, reset_fault;
} NsInput;

typedef struct {
    float torque[6], raw[6], target_q[4], estimated_length[2];
    float velocity, filtered_velocity, yaw_rate, target_velocity, target_yaw, target_length;
    float position_error, yaw_error, turn_transfer_n; /* + shifts support toward right */
    uint32_t phase, fault, clipped, enable_mask;
} NsOutput;

typedef struct {
    float position_error, yaw_error, velocity_cmd, yaw_cmd, length, length_rate;
    float v, yaw_rate, pitch_rate, hip_rate[4], ready_time, overload, contact_loss, tracking_time;
    uint32_t phase, fault, mode, seen_safe, initialized, driving, turning;
} NsController;

/* Hardware-independent. This module has no CAN, flash, reset or power control. */
int ns_check_config(const NsConfig *cfg);
void ns_reset(NsController *c, float length);
void ns_step(NsController *c, const NsConfig *cfg, const NsInput *in, NsOutput *out);
uint32_t ns_sizeof(unsigned kind);
#ifdef __cplusplus
}
#endif
#endif
