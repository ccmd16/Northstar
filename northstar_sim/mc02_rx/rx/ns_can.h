#ifndef NS_CAN_H
#define NS_CAN_H
#include "ns_chassis.h"
#ifdef __cplusplus
extern "C" {
#endif

/* Classic 11-bit data frames. HAL adapter must reject RTR, extended and FD frames.
 * Only byte conversion here. This module never opens a CAN bus. */
typedef struct {
    uint16_t id;
    uint8_t bus, dlc, data[8];
} NsFrame;
typedef struct {
    uint16_t tx, rx;       /* DM MIT command id (1..15) and feedback arbitration id */
    uint8_t bus;
    int8_t sign;
    float zero, ratio, efficiency; /* ratio = motor output turns / arm turns */
    float pmax, vmax, tmax;       /* verified drive protocol limits in SI */
    float limit_nm;              /* maximum permitted torque at arm */
} NsJointMap;
typedef struct {
    uint8_t bus, id;       /* C620 id 1..8, not an arbitration ID */
    int8_t sign;
    float gearbox, extra, efficiency; /* installed gearbox, gearbox-out / wheel */
    float gearbox_nm_per_a; /* output shaft torque/current, already includes gearbox */
    float limit_a;
} NsWheelMap;
typedef struct {
    NsJointMap joint[4];   /* L217, L117, R217, R117 */
    NsWheelMap wheel[2];   /* left, right */
    uint32_t timeout_us, ack_timeout_us;
    uint8_t group_exclusive, calibration_verified; /* explicitly signed off */
} NsMap;
typedef struct {
    float q, rate, torque_nm, temperature;
    int16_t raw_current;
    uint16_t rotor_count;
    uint8_t status;
    uint32_t time_us, seq;
} NsMotor;
typedef struct { NsMotor motor[6]; uint32_t seen, malformed; } NsFeedback;
typedef struct { NsFrame frame[6]; uint8_t count; } NsBatch;
enum { NS_DM_OFF=0, NS_DM_ON=1, NS_DM_TORQUE=2, NS_DM_MASK=0x1b, NS_ALL=0x3f };

/* ns_map_valid checks topology and conversions. It does NOT authorize output. */
int ns_map_valid(const NsMap *map);
/* 1 decoded, 0 unrelated, -1 rejected. Feed a single serialized stream. */
int ns_receive(NsFeedback *f,const NsMap *map,const NsFrame *frame,uint32_t now_us);
/* Copy into a snapshot; caller supplies independent IMU, supply, RC, support and timing. */
uint32_t ns_feedback_input(const NsFeedback *f,const NsMap *map,uint32_t now_us,NsInput *in);
/* Build an all-or-nothing virtual batch for a dedicated C620 group.
 * No frames (including OFF) may be addressed via an unverified route.
 * NS_DM_ON and NS_DM_OFF always set both C620 current commands to zero. */
int ns_pack(const NsMap *map,unsigned action,const NsOutput *out,NsBatch *batch);
#ifdef __cplusplus
}
#endif
#endif
