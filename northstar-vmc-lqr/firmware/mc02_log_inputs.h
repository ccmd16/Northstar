#ifndef MC02_LOG_INPUTS_H
#define MC02_LOG_INPUTS_H

#include "northstar/ns_tf_log.h"

void Mc02LogInit(void);
void Mc02ClockPoll(void);
ns_tf_time_t Mc02ClockGet(uint32_t now);
uint8_t Mc02ClockStatus(uint32_t now);
uint8_t Mc02ClockBoot(void);
void Mc02PowerStart(void);
void Mc02PowerCollect(ns_tf_power_t *power);
uint32_t Mc02ResetFlags(void);

#endif
