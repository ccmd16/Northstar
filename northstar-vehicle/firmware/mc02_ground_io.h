#ifndef MC02_GROUND_IO_H
#define MC02_GROUND_IO_H

#include "northstar/ns_ground_balance.h"
#include "northstar/ns_types.h"

void mc02_clock_init(void);
uint32_t mc02_cycles(void);
uint32_t mc02_uptime_ms(void);
bool mc02_watchdog_start(void);
void mc02_watchdog_feed(void);
void mc02_rc_init(void);
void mc02_rc_read(ns_ground_radio_t *radio);
bool mc02_can_init(void);
bool mc02_can_connect(void);
void mc02_can_disconnect(void);
bool mc02_can_healthy(void);
bool mc02_can_read(ns_can_frame_t *frame);
typedef enum { MC02_CAN_SENT, MC02_CAN_CANCELLED, MC02_CAN_TX_FAULT } mc02_can_tx_result_t;
mc02_can_tx_result_t mc02_can_send(const ns_ground_frame_t *frame);
bool mc02_imu_init(void);
void mc02_imu_poll(void);
bool mc02_imu_read(float acceleration_g[3], float rotation_rad_s[3]);

#endif
