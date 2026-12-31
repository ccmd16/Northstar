#ifndef NORTHSTAR_NS_VMC_H_
#define NORTHSTAR_NS_VMC_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Exact planar Virtual Model Control (VMC) kinematics & Jacobian for the
 * Northstar coaxial closed-chain leg (derived directly from northstar.urdf).
 *
 * Joint coordinates (software angles relative to A320 reference, rad):
 *   q_front_sw : front coaxial hip angle (arm117, J3 left / J5 right)
 *   q_rear_sw  : rear coaxial hip angle  (arm217, J4 left / J6 right)
 *
 * Virtual polar coordinates (hip -> wheel vector in chassis XZ frame):
 *   L0_m       : virtual leg length |hip -> wheel| (m), physical range ~0.132..0.320 m
 *   theta0_rad : virtual leg angle from -Z (straight down), POSITIVE = wheel swept BACKWARD (-X)
 *
 * Virtual forces / torques (per leg, acting from hip onto wheel/ground):
 *   F0_n       : axial extension force along +L0 (N, positive pushes wheel downward against ground)
 *   Tp_nm      : virtual hip torque along +theta0 (N*m, positive pushes leg backward -> reacts nose-UP on body)
 */
typedef struct {
    bool   valid;
    double L0_m;
    double theta0_rad;
    double L0_dot_mps;
    double theta0_dot_rads;
    double wheel_x_m;      /* Wheel X in hip frame (+ forward) */
    double wheel_z_m;      /* Wheel Z in hip frame (+ up, negative downward) */
    double beta_rad;       /* Internal 4-bar / parallelogram rocker angle */
    double J[2][2];        /* J = d[L0, theta0] / d[q_front_sw, q_rear_sw] */
} ns_vmc_leg_t;

/* Solve exact forward kinematics, virtual velocities, and 2x2 VMC Jacobian. */
bool ns_vmc_forward(double        q_front_sw_rad,
                    double        q_rear_sw_rad,
                    double        dq_front_rads,
                    double        dq_rear_rads,
                    ns_vmc_leg_t *out);

/* Map virtual force [F0, Tp]^T to joint torques [tau_front, tau_rear]^T = J^T * [F0, Tp]^T. */
void ns_vmc_force_to_torque(const ns_vmc_leg_t *leg,
                            double              F0_n,
                            double              Tp_nm,
                            double             *tau_front_nm,
                            double             *tau_rear_nm);

/* Estimate vertical ground support force F_N (N) from measured hip torques via inv(J^T). */
double ns_vmc_estimate_support_fn(const ns_vmc_leg_t *leg,
                                  double              tau_front_meas_nm,
                                  double              tau_rear_meas_nm,
                                  double              theta_world_rad);

/* Analytical inverse kinematics (L0_m, theta0_rad) -> (q_front_sw_rad, q_rear_sw_rad) via Newton-Raphson. */
bool ns_vmc_inverse(double  L0_target_m,
                    double  theta0_target_rad,
                    double *q_front_sw_out,
                    double *q_rear_sw_out);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_VMC_H_ */
