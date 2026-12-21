#ifndef NS_OBSERVE_H
#define NS_OBSERVE_H
#include "ns_can.h"
#include "ns_sensors.h"
#ifdef __cplusplus
extern "C" {
#endif

/* First boot, listen only. Serialize callbacks or hand off via a queue.
 * No runtime, controller, actuator, power, filesystem or transmit interface. */
enum { NS_OBS_IDS=32 };
typedef struct {
    uint32_t count, latest_us, gap_min_us, gap_max_us;
    NsFrame last;
} NsObservedId;
typedef struct {
    NsObservedId id[NS_OBS_IDS];
    uint32_t used, overflow, invalid, unrelated, malformed, rc_ok, rc_bad;
    NsFeedback fb;
    NsRc rc;
} NsObserver;
typedef struct {
    NsInput input;
    int16_t raw_channel[4], wheel_raw_current[2];
    uint16_t wheel_count[2];
    uint8_t switches[2], dm_status[4], have_map, fresh_radio_frame;
    uint32_t dm_enabled, age_us[6];
} NsObservation;
void ns_observe_init(NsObserver *s);
/* With map == NULL this still discovers (bus,id), DLC, rate and raw data.
 * Change maps only between sessions, followed by ns_observe_init. */
int ns_observe_frame(NsObserver *s,const NsMap *map,const NsFrame *rx,uint32_t now_us);
int ns_observe_dbus(NsObserver *s,const uint8_t *p,size_t n,uint32_t now_us);
/* Missing maps do not invent a polarity, angle or switch assignment. */
void ns_observe_snapshot(const NsObserver *s,const NsMap *map,const NsRcMap *rcmap,
                         const NsImuMap *imu,const float q[4],const float gyro[3],
                         uint32_t imu_stamp_us,uint32_t now_us,NsObservation *out);
#ifdef __cplusplus
}
#endif
#endif
