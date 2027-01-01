#ifndef NORTHSTAR_MC02_HI91_RX_H
#define NORTHSTAR_MC02_HI91_RX_H

#include "northstar/ns_hi91.h"

/* USART10 on MC02 P15: PE2 = RX (AF4), PE3 = TX (AF4), auto-baud + auto-swap + all-port pin scanner */
void mc02_hi91_init(void);
void mc02_hi91_poll(uint32_t now_ms);
const ns_hi91_t *mc02_hi91_latest(void);
uint32_t mc02_hi91_errors(void);
void     mc02_hi91_error_detail(uint32_t *fe, uint32_t *ore, uint32_t *full);
uint32_t mc02_hi91_bytes(void);
uint32_t mc02_hi91_baud(void);
uint32_t mc02_hi91_swap(void);
uint32_t mc02_hi91_sample_raw(uint8_t out[32]);
void     mc02_hi91_get_scan(uint16_t *tog_mask, uint16_t *lvl_mask);

#endif
