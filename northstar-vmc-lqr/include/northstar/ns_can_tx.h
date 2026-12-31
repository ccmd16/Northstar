#ifndef NORTHSTAR_NS_CAN_TX_H_
#define NORTHSTAR_NS_CAN_TX_H_

#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Vendor-spec CAN TX frame encoders (Classic Standard 11-bit ID, DLC=8):
 *   - DJI C620: 0x200 slots 1..4 (dji-c620.pdf pp. 14-15)
 *   - Damiao J8009-2EC MIT mode: ESC_ID 0x003..0x006 (damiao-j8009-2ec-v1.1.pdf pp. 14-17)
 * Note: Set-Zero (0xFE) is intentionally omitted; zeros are kept in software.
 */

uint16_t ns_damiao_float_to_uint(double x, double x_min, double x_max, uint8_t bits);

void ns_can_encode_c620_0x200(int16_t curr_id1,
                              int16_t curr_id2,
                              int16_t curr_id3,
                              int16_t curr_id4,
                              ns_can_frame_t *out);

int16_t ns_c620_amps_to_raw(double amps, double max_abs_amps);

void ns_can_encode_dm_enable(uint16_t esc_id, ns_can_frame_t *out);
void ns_can_encode_dm_disable(uint16_t esc_id, ns_can_frame_t *out);
void ns_can_encode_dm_clear_faults(uint16_t esc_id, ns_can_frame_t *out);

void ns_can_encode_dm_mit(uint16_t esc_id,
                          double   p_des_rad,
                          double   v_des_rad_s,
                          double   kp,
                          double   kd,
                          double   t_ff_nm,
                          double   pmax_rad,
                          double   vmax_rad_s,
                          double   tmax_nm,
                          ns_can_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_CAN_TX_H_ */
