#ifndef NORTHSTAR_MC02_HI91_RX_H
#define NORTHSTAR_MC02_HI91_RX_H

#include "northstar/ns_hi91.h"

/* USART10 receives only. No sensor or actuator command path. */
void mc02_hi91_init(void);
void mc02_hi91_poll(void);
const ns_hi91_t *mc02_hi91_latest(void);
uint32_t mc02_hi91_errors(void);
uint32_t mc02_hi91_bytes(void);

#endif
