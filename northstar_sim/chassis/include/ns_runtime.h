#ifndef NS_RUNTIME_H
#define NS_RUNTIME_H
#include "ns_can.h"
#ifdef __cplusplus
extern "C" {
#endif

/* Platform boundary. No direct access to HAL, CAN, USB or power switches.
 * The caller serializes receive events and takes consistent sensor snapshots. */
enum { NS_GATE_IDLE, NS_GATE_WAIT, NS_GATE_ACTIVE, NS_GATE_LOCKED, NS_GATE_STOPPING };
enum { NS_F_ACK=16384u, NS_F_BUS=32768u, NS_F_MAP=65536u };
typedef struct {
    NsController core;
    NsMap map;
    uint32_t stage, mode, started, last_tick, seq[6], last_fault;
    uint8_t first_tick;
} NsRuntime;
typedef struct {
    NsInput sample;
    NsOutput out;
    NsBatch tx;
    uint32_t gate, dm_enabled, fresh;
    uint8_t dm_disabled_confirmed;
} NsCycle;

void ns_runtime_init(NsRuntime *rt,const NsMap *map,float prepared_length);
/* sensors carries mode, fresh_imu/rc, safety_ok, supported, voltage, attitude,
 * rates and operator intent. The motor fields and dt are replaced here.
 * bus_ok includes previous sends, queues, bus status and independent watchdog.
 * An empty batch always means "no valid route": request external inhibition. */
void ns_runtime_step(NsRuntime *rt,const NsConfig *cfg,const NsFeedback *fb,
                     const NsInput *sensors,uint32_t now_us,int bus_ok,NsCycle *cycle);
#ifdef __cplusplus
}
#endif
#endif
