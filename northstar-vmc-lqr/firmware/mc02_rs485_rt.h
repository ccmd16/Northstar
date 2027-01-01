#ifndef NORTHSTAR_MC02_RS485_RT_H_
#define NORTHSTAR_MC02_RS485_RT_H_

#include "northstar/ns_rs485_rt.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Bare-metal interrupt-driven USART2-485 driver for DM-MC02-H7 (64 MHz HSI).
 * Pins: PD4 (DE, AF7, hardware AUTO_DE), PD5 (TX, AF7), PD6 (RX, AF7), 921600 8N1.
 */
void mc02_rs485_rt_init(void);
void mc02_rs485_rt_poll(uint32_t now_ms);
bool mc02_rs485_rt_send_master(const ns_rs485_master_msg_t *msg);

bool mc02_rs485_rt_is_online(uint32_t now_ms);
const ns_rs485_slave_msg_t *mc02_rs485_rt_latest_slave(void);
uint32_t mc02_rs485_rt_rx_ok(void);
uint32_t mc02_rs485_rt_rx_err(void);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_MC02_RS485_RT_H_ */
