#ifndef NORTHSTAR_NS_HI91_IMU_H_
#define NORTHSTAR_NS_HI91_IMU_H_

#include "northstar/ns_hi91.h"
#include "northstar/ns_vmc_lqr.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * External HI14R (HI91 protocol) -> Northstar chassis ns_vmc_imu_t adapter.
 * Verified on 20,598 TF-card samples (IMU0004.CSV / IMU0005.CSV) with [2, -1, 3]
 * body-frame mapping (+hi_y fwd, -hi_x left, +hi_z up) and +/-180 deg yaw unwrap.
 */
typedef struct {
    bool   have_yaw;
    double last_yaw_raw_rad;
    double yaw_cont_rad;
} ns_hi91_imu_state_t;

void ns_hi91_imu_init(ns_hi91_imu_state_t *st);

bool ns_hi91_to_vmc_imu(ns_hi91_imu_state_t *st,
                        const ns_hi91_t     *hi,
                        uint32_t             now_ms,
                        uint64_t             now_us,
                        ns_vmc_imu_t        *out);

/*
 * Dual-IMU complementary fusion ("双板配合"):
 *   - Fast 0-lag dynamic channel (gyro, accel, transient pitch/roll/yaw): BMI088 SPI2 @ 1 kHz
 *   - Slow DC horizontal-plane reference anchor (<0.12 Hz when quiet): external HI14R
 *   - Seamless BMI088-only continuity on HI14R dropout/CRC glitch (zero mid-air kills)
 */
typedef struct {
    bool     offset_ready;
    uint32_t init_samples;
    double   pitch_offset_rad;
    double   roll_offset_rad;
    bool     have_bmi_yaw;
    double   last_bmi_yaw_raw_rad;
    double   bmi_yaw_cont_rad;
} ns_dual_imu_state_t;

void ns_dual_imu_init(ns_dual_imu_state_t *st);

bool ns_dual_imu_fuse(ns_dual_imu_state_t *st,
                      const ns_vmc_imu_t  *bmi,
                      const ns_vmc_imu_t  *hi,
                      uint64_t             now_us,
                      double               dt_s,
                      ns_vmc_imu_t        *out);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_HI91_IMU_H_ */
