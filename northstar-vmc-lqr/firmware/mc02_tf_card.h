#ifndef NORTHSTAR_MC02_TF_CARD_H_
#define NORTHSTAR_MC02_TF_CARD_H_

#include "northstar/ns_tf_log.h"

#include <stdbool.h>
#include <stdint.h>

typedef void (*ns_tf_uart_puts_fn)(const char *s);

void mc02_tf_init(ns_tf_uart_puts_fn puts_fn);
void mc02_tf_service(uint32_t now_ms, uint8_t ctrl_mode, ns_tf_ring_t *ring, uint8_t cmd);
bool mc02_tf_is_busy_uart(void);
bool mc02_tf_is_mounted(void);
int32_t mc02_tf_last_err(void);

#endif /* NORTHSTAR_MC02_TF_CARD_H_ */
