#include "northstar/ns_hi91_imu.h"

#include <math.h>
#include <string.h>

#define NS_HI91_PI 3.14159265358979323846
#define NS_HI91_G  9.80665

static double ns_hi91_wrap_pi(double rad) {
    while (rad >  NS_HI91_PI) rad -= 2.0 * NS_HI91_PI;
    while (rad < -NS_HI91_PI) rad += 2.0 * NS_HI91_PI;
    return rad;
}

void ns_hi91_imu_init(ns_hi91_imu_state_t *st) {
    if (st == NULL) return;
    memset(st, 0, sizeof(*st));
}

bool ns_hi91_to_vmc_imu(ns_hi91_imu_state_t *st,
                        const ns_hi91_t     *hi,
                        uint32_t             now_ms,
                        uint64_t             now_us,
                        ns_vmc_imu_t        *out) {
    double roll_rad, pitch_rad, yaw_raw_rad;
    double p_rads, q_rads, r_rads;
    double ax_g;
    double sr, cr, cp, tp;

    if (st == NULL || out == NULL) return false;
    if (!ns_hi91_fresh_hi14r(hi, now_ms)) {
        out->valid = false;
        out->timestamp_us = now_us;
        return false;
    }

    /* Verified HI14R -> Northstar Euler alignment (IMU0004.CSV, RMS 0.52 deg):
     *   chassis_roll  = +hi_rpy[0]
     *   chassis_pitch = -hi_rpy[1] (nose-down positive)
     *   chassis_yaw   = +hi_rpy[2] (CCW positive, unwrapped continuously)
     */
    roll_rad    =  ((double)hi->rpy_deg[0]) * NS_DEG_TO_RAD;
    pitch_rad   = -((double)hi->rpy_deg[1]) * NS_DEG_TO_RAD;
    yaw_raw_rad =  ((double)hi->rpy_deg[2]) * NS_DEG_TO_RAD;

    if (!isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_raw_rad)) {
        out->valid = false;
        out->timestamp_us = now_us;
        return false;
    }

    if (!st->have_yaw) {
        st->last_yaw_raw_rad = yaw_raw_rad;
        st->yaw_cont_rad     = yaw_raw_rad;
        st->have_yaw         = true;
    } else {
        double dy = ns_hi91_wrap_pi(yaw_raw_rad - st->last_yaw_raw_rad);
        st->yaw_cont_rad    += dy;
        st->last_yaw_raw_rad = yaw_raw_rad;
    }

    /* Verified [2, -1, 3] body-frame gyro/accel mapping: +hi_y, -hi_x, +hi_z */
    p_rads =  ((double)hi->gyro_dps[1]) * NS_DEG_TO_RAD;
    q_rads = -((double)hi->gyro_dps[0]) * NS_DEG_TO_RAD;
    r_rads =  ((double)hi->gyro_dps[2]) * NS_DEG_TO_RAD;
    ax_g   =  (double)hi->accel_g[1];

    if (!isfinite(p_rads) || !isfinite(q_rads) || !isfinite(r_rads) || !isfinite(ax_g)) {
        out->valid = false;
        out->timestamp_us = now_us;
        return false;
    }

    sr = sin(roll_rad);
    cr = cos(roll_rad);
    cp = cos(pitch_rad);
    if (fabs(cp) < 0.25) cp = (cp >= 0.0) ? 0.25 : -0.25;
    tp = sin(pitch_rad) / cp;

    out->valid            = true;
    out->timestamp_us     = now_us;
    out->pitch_rad        = pitch_rad;
    out->pitch_rate_rad_s = q_rads * cr - r_rads * sr;
    out->roll_rad         = roll_rad;
    out->roll_rate_rad_s  = p_rads + tp * (q_rads * sr + r_rads * cr);
    out->yaw_rad          = st->yaw_cont_rad;
    out->yaw_rate_rad_s   = (q_rads * sr + r_rads * cr) / cp;
    out->accel_fwd_mps2   = NS_HI91_G * (ax_g + sin(pitch_rad));
    return true;
}

void ns_dual_imu_init(ns_dual_imu_state_t *st) {
    if (st == NULL) return;
    memset(st, 0, sizeof(*st));
}

bool ns_dual_imu_fuse(ns_dual_imu_state_t *st,
                      const ns_vmc_imu_t  *bmi,
                      const ns_vmc_imu_t  *hi,
                      uint64_t             now_us,
                      double               dt_s,
                      ns_vmc_imu_t        *out) {
    bool bmi_ok = (bmi != NULL && bmi->valid &&
                   isfinite(bmi->pitch_rad) && isfinite(bmi->pitch_rate_rad_s) &&
                   isfinite(bmi->roll_rad) && isfinite(bmi->roll_rate_rad_s) &&
                   isfinite(bmi->yaw_rad) && isfinite(bmi->yaw_rate_rad_s) &&
                   isfinite(bmi->accel_fwd_mps2));
    bool hi_ok = (hi != NULL && hi->valid &&
                  isfinite(hi->pitch_rad) && isfinite(hi->roll_rad) &&
                  isfinite(hi->yaw_rad));

    if (st == NULL || out == NULL) return false;
    if (dt_s <= 0.0 || dt_s > 0.05) dt_s = 0.002;

    if (bmi_ok) {
        if (!st->have_bmi_yaw) {
            st->last_bmi_yaw_raw_rad = bmi->yaw_rad;
            st->bmi_yaw_cont_rad     = hi_ok ? hi->yaw_rad : bmi->yaw_rad;
            st->have_bmi_yaw         = true;
        } else {
            double dy = ns_hi91_wrap_pi(bmi->yaw_rad - st->last_bmi_yaw_raw_rad);
            st->bmi_yaw_cont_rad    += dy;
            st->last_bmi_yaw_raw_rad = bmi->yaw_rad;
        }

        if (hi_ok) {
            double dp = hi->pitch_rad - bmi->pitch_rad;
            double dr = hi->roll_rad  - bmi->roll_rad;
            if (fabs(dp) < 12.0 * NS_DEG_TO_RAD && fabs(dr) < 12.0 * NS_DEG_TO_RAD) {
                if (!st->offset_ready) {
                    st->pitch_offset_rad = dp;
                    st->roll_offset_rad  = dr;
                    st->offset_ready     = true;
                    st->init_samples     = 1UL;
                } else {
                    bool quiet = (fabs(bmi->pitch_rate_rad_s) < 0.25 &&
                                  fabs(bmi->roll_rate_rad_s)  < 0.25);
                    if (st->init_samples < 100UL) {
                        double a = 0.08;
                        st->pitch_offset_rad += a * (dp - st->pitch_offset_rad);
                        st->roll_offset_rad  += a * (dr - st->roll_offset_rad);
                        ++st->init_samples;
                    } else if (quiet) {
                        /* 与交接包里已编译的 CAND_FINAL_B 保持一致。 */
                        double a = dt_s / 1.5;
                        if (a > 0.01) a = 0.01;
                        st->pitch_offset_rad += a * (dp - st->pitch_offset_rad);
                        st->roll_offset_rad  += a * (dr - st->roll_offset_rad);
                    }
                }
            }
        }

        *out                  = *bmi;
        out->valid            = true;
        out->timestamp_us     = now_us;
        out->pitch_rad        = bmi->pitch_rad + st->pitch_offset_rad;
        out->roll_rad         = bmi->roll_rad  + st->roll_offset_rad;
        out->yaw_rad          = st->bmi_yaw_cont_rad;
        return true;
    }

    if (hi_ok) {
        *out              = *hi;
        out->valid        = true;
        out->timestamp_us = now_us;
        return true;
    }

    memset(out, 0, sizeof(*out));
    out->valid        = false;
    out->timestamp_us = now_us;
    return false;
}
