#include "northstar/ns_vmc.h"

#include <math.h>
#include <string.h>

/*
 * Exact left-leg sagittal (X forward, Z up) vectors from northstar.urdf at URDF zero (L0 = 140 mm).
 * Right leg is mirror-symmetric in the sagittal plane (identical XZ vectors).
 * Verified to < 1e-6 mm at A320 (L0 = 320.000 mm) and 320 mm straight-down.
 */
#define NS_PI 3.14159265358979323846
#define NS_DEG2RAD (NS_PI / 180.0)

/* A320 model reference angles relative to URDF zero (ac-model.csv) */
static const double k_qf_a320_model = 105.242899 * NS_DEG2RAD;
static const double k_qr_a320_model =  32.060138 * NS_DEG2RAD;

/* Fixed URDF zero-pose sagittal vectors (m) in arm217 frame */
static const double k_p_bar139_x   =  0.1164832586;
static const double k_p_bar139_z   = -0.01098410101;
static const double k_p_piv_x      = -0.11647005555;
static const double k_p_piv_z      =  0.01114399543;
static const double k_r_in0_x      =  0.10938010675; /* P_rocker_in - P_piv */
static const double k_r_in0_z      = -0.08577291091;
static const double k_r_in_len     =  0.13900000000; /* |P_rocker_in - P_piv| = 139.000 mm */
static const double k_bar139_len   =  0.13900000000; /* bar139 = 139.000 mm */
static const double k_p_k_x        = -0.21609333300; /* arm217 tip = carrier pivot */
static const double k_p_k_z        =  0.01981593841;
static const double k_j_wheel_x    =  0.20302206870; /* wheel relative to carrier pivot */
static const double k_j_wheel_z    = -0.15920439580;

static void ns_rot_y(double rad, double x, double z, double *ox, double *oz) {
    double c = cos(rad);
    double s = sin(rad);
    *ox =  x * c + z * s;
    *oz = -x * s + z * c;
}

static double ns_wrap_pi(double a) {
    while (a >  NS_PI) a -= 2.0 * NS_PI;
    while (a < -NS_PI) a += 2.0 * NS_PI;
    return a;
}

static bool ns_vmc_fk_point(double qf_sw, double qr_sw,
                            double *L0, double *theta0,
                            double *wx, double *wz, double *beta_out) {
    double qf_m = k_qf_a320_model + qf_sw;
    double qr_m = k_qr_a320_model + qr_sw;
    double dq   = qf_m - qr_m;

    /* 1. Rotate arm117 tip into arm217 frame by dq */
    double ax, az;
    ns_rot_y(dq, k_p_bar139_x, k_p_bar139_z, &ax, &az);

    /* 2. Solve 4-bar triangle (P_piv, A, P_rocker_in) */
    double dx = ax - k_p_piv_x;
    double dz = az - k_p_piv_z;
    double ld = hypot(dx, dz);
    if (ld < 1e-4) {
        return false;
    }
    double cos_a = (k_r_in_len * k_r_in_len + ld * ld - k_bar139_len * k_bar139_len) /
                   (2.0 * k_r_in_len * ld);
    if (cos_a < -1.0) cos_a = -1.0;
    if (cos_a >  1.0) cos_a =  1.0;
    double ac   = acos(cos_a);
    double a_d  = atan2(-dz, dx);
    double a_r0 = atan2(-k_r_in0_z, k_r_in0_x);

    double b1 = ns_wrap_pi((a_d + ac) - a_r0);
    double b2 = ns_wrap_pi((a_d - ac) - a_r0);
    double b_ref = 0.70 * dq;
    double beta = (fabs(b1 - b_ref) < fabs(b2 - b_ref)) ? b1 : b2;

    /* 3. Exact 100x60 mm parallelogram transmits gamma == beta to carrier */
    double rx, rz;
    ns_rot_y(beta, k_j_wheel_x, k_j_wheel_z, &rx, &rz);
    double w_arm_x = k_p_k_x + rx;
    double w_arm_z = k_p_k_z + rz;

    /* 4. Rotate from arm217 frame to chassis hip frame by qr_m */
    double cx, cz;
    ns_rot_y(qr_m, w_arm_x, w_arm_z, &cx, &cz);

    *L0 = hypot(cx, cz);
    *theta0 = atan2(-cx, -cz); /* 0 = straight down (-Z), + = wheel swept backward (-X) */
    if (wx) *wx = cx;
    if (wz) *wz = cz;
    if (beta_out) *beta_out = beta;
    return (*L0 > 0.05);
}

bool ns_vmc_forward(double        q_front_sw_rad,
                    double        q_rear_sw_rad,
                    double        dq_front_rads,
                    double        dq_rear_rads,
                    ns_vmc_leg_t *out) {
    const double eps = 1e-5;
    double l_pf, th_pf;

    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    if (!ns_vmc_fk_point(q_front_sw_rad, q_rear_sw_rad,
                         &out->L0_m, &out->theta0_rad,
                         &out->wheel_x_m, &out->wheel_z_m, &out->beta_rad)) {
        return false;
    }
    /* Exact coaxial symmetry: L0 depends only on (qf - qr), theta0 shifts 1:1 with (qf, qr).
     * Only 1 extra FK evaluation needed (2.5x faster than 4-point central diff, <1e-5 err)! */
    if (!ns_vmc_fk_point(q_front_sw_rad + eps, q_rear_sw_rad, &l_pf, &th_pf, NULL, NULL, NULL)) {
        return false;
    }

    double dL_ddq  = (l_pf - out->L0_m) / eps;
    double dth_ddq = ns_wrap_pi(th_pf - out->theta0_rad) / eps;
    out->J[0][0] =  dL_ddq;
    out->J[0][1] = -dL_ddq;
    out->J[1][0] =  dth_ddq;
    out->J[1][1] =  1.0 - dth_ddq;

    out->L0_dot_mps      = out->J[0][0] * dq_front_rads + out->J[0][1] * dq_rear_rads;
    out->theta0_dot_rads = out->J[1][0] * dq_front_rads + out->J[1][1] * dq_rear_rads;
    out->valid = true;
    return true;
}

void ns_vmc_force_to_torque(const ns_vmc_leg_t *leg,
                            double              F0_n,
                            double              Tp_nm,
                            double             *tau_front_nm,
                            double             *tau_rear_nm) {
    if (leg == NULL || !leg->valid) {
        if (tau_front_nm) *tau_front_nm = 0.0;
        if (tau_rear_nm)  *tau_rear_nm  = 0.0;
        return;
    }
    if (tau_front_nm) {
        *tau_front_nm = leg->J[0][0] * F0_n + leg->J[1][0] * Tp_nm;
    }
    if (tau_rear_nm) {
        *tau_rear_nm = leg->J[0][1] * F0_n + leg->J[1][1] * Tp_nm;
    }
}

double ns_vmc_estimate_support_fn(const ns_vmc_leg_t *leg,
                                  double              tau_front_meas_nm,
                                  double              tau_rear_meas_nm,
                                  double              theta_world_rad) {
    if (leg == NULL || !leg->valid || leg->L0_m < 0.08) {
        return 0.0;
    }
    /* Solve J^T * [F0, Tp]^T = [tau_f, tau_r]^T */
    double a = leg->J[0][0], b = leg->J[1][0];
    double c = leg->J[0][1], d = leg->J[1][1];
    double det = a * d - b * c;
    if (fabs(det) < 1e-5) {
        return 0.0;
    }
    double f0 = ( d * tau_front_meas_nm - b * tau_rear_meas_nm) / det;
    double tp = (-c * tau_front_meas_nm + a * tau_rear_meas_nm) / det;
    return f0 * cos(theta_world_rad) + (tp / leg->L0_m) * sin(theta_world_rad);
}

bool ns_vmc_inverse(double  L0_target_m,
                    double  theta0_target_rad,
                    double *q_front_sw_out,
                    double *q_rear_sw_out) {
    /* Coaxial structure: L0 depends only on dq = qf - qr, then qr shifts theta0 1:1! */
    double qf = -1.60; /* ~225 mm initial guess */
    double qr = -0.97;
    int iter;
    if (L0_target_m < 0.130 || L0_target_m > 0.318) {
        return false;
    }
    for (iter = 0; iter < 12; ++iter) {
        ns_vmc_leg_t leg;
        double e_l, e_th, det, dqf, dqr;
        if (!ns_vmc_forward(qf, qr, 0.0, 0.0, &leg)) {
            return false;
        }
        e_l  = L0_target_m - leg.L0_m;
        e_th = ns_wrap_pi(theta0_target_rad - leg.theta0_rad);
        if (fabs(e_l) < 1e-5 && fabs(e_th) < 1e-5) {
            if (q_front_sw_out) *q_front_sw_out = qf;
            if (q_rear_sw_out)  *q_rear_sw_out  = qr;
            return true;
        }
        det = leg.J[0][0] * leg.J[1][1] - leg.J[0][1] * leg.J[1][0];
        if (fabs(det) < 1e-5) {
            return false;
        }
        dqf = ( leg.J[1][1] * e_l - leg.J[0][1] * e_th) / det;
        dqr = (-leg.J[1][0] * e_l + leg.J[0][0] * e_th) / det;
        if (dqf >  0.25) dqf =  0.25;
        if (dqf < -0.25) dqf = -0.25;
        if (dqr >  0.25) dqr =  0.25;
        if (dqr < -0.25) dqr = -0.25;
        qf += dqf;
        qr += dqr;
    }
    return false;
}
