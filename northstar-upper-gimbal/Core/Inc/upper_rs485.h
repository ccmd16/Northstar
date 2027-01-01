#ifndef NORTHSTAR_UPPER_RS485_H_
#define NORTHSTAR_UPPER_RS485_H_

#include "main.h"
#include "ns_rs485_rt.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Upper MC02-H7 USART2-485 Slave Driver (PD4 DE, PD5 TX, PD6 RX, 921600 8N1).
 * Uses hardware RS485 AUTO_DE (CR3.DEM) and interrupt-driven RX/TX ring buffers.
 */
void UpperRs485_Init(void);
void UpperRs485_IrqHandler(void);

/* Drain RX ring; returns 1 if a new CRC-valid Master frame was received. */
int  UpperRs485_Poll(uint32_t now_ms, ns_rs485_master_msg_t *out_master);
int  UpperRs485_SendSlave(const ns_rs485_slave_msg_t *msg);

int  UpperRs485_IsOnline(uint32_t now_ms);
uint32_t UpperRs485_RxOkCount(void);
uint32_t UpperRs485_RxErrCount(void);
uint32_t UpperRs485_TxCount(void);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_UPPER_RS485_H_ */
