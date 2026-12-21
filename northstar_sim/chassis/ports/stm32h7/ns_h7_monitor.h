#ifndef NS_H7_MONITOR_H
#define NS_H7_MONITOR_H
#include "stm32h7xx_hal.h"
#include "ns_observe.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional STM32H7 adapter, separate from the portable library. Call only on
 * an initialized, powered, started classic FDCAN in bus monitoring mode.
 * Consume at most one frame. Use a single owner for HAL and the observer.
 * Timestamp at dequeue, not SOF. Never send, ACK, start or change modes. */
typedef enum {
    NS_H7_CONFIG = -3, NS_H7_READ = -2, NS_H7_REJECTED = -1,
    NS_H7_EMPTY = 0, NS_H7_OBSERVED = 1, NS_H7_DECODED = 2
} NsH7Result;
NsH7Result ns_h7_monitor_one(NsObserver *obs, const NsMap *map,
        FDCAN_HandleTypeDef *h, uint8_t bus, uint32_t fifo, uint32_t now_us);

#ifdef __cplusplus
}
#endif
#endif
