#ifndef NORTHSTAR_NS_FEEDER_H_
#define NORTHSTAR_NS_FEEDER_H_

#include "northstar/ns_rs485_rt.h"
#include "northstar/ns_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Northstar Lower-Board Feeder M2006/C610 Controller (FDCAN1)
 * Verified Northstar bus ID: Feedback 0x207 (Motor ID 7), Command 0x1FF slot 3 (bytes [4..5]).
 * Control law ported directly from Falcon_sentry feeder_ctrl.c:
 *   - 250 Hz (4 ms), 12000 RPM nominal (20 Hz), 280 ms soft ramp
 *   - Stall detection (140 ms no progress) -> 2-turn auto-reverse unjam -> 300 ms cooldown
 */

#define NS_FEEDER_CAN_RX_ID   0x207U
#define NS_FEEDER_CAN_TX_ID   0x1FFU
#define NS_FEEDER_CONTROL_MS  4U
#define NS_FEEDER_TIMEOUT_MS  100U
#define NS_FEEDER_COUNTS      8192

typedef enum {
    NS_FEED_NORMAL       = 0U,
    NS_FEED_WAIT_REVERSE = 1U,
    NS_FEED_REVERSING    = 2U,
    NS_FEED_WAIT_FORWARD = 3U
} ns_feed_recovery_t;

typedef struct {
    uint32_t frames;
    uint32_t last_ms;
    uint32_t bad;
    int32_t  angle;
    int16_t  rpm;
    int16_t  current;
    int16_t  cmd;
    int32_t  target;
    int32_t  position;
    float    filtered;
    float    integral;
    uint32_t start_ms;
    uint32_t sent_ms;
    uint32_t progress_ms;
    uint32_t normal_since_ms;
    int32_t  goal;
    int32_t  window_pos;
    int32_t  reverse_pos;
    uint8_t  recovery;
    uint8_t  retries;
    bool     online;
    bool     feeding;
    bool     stall_flag;
} ns_feeder_t;

typedef struct {
    uint32_t        now_ms;
    bool            bus_off;
    bool            allow_enable;
    bool            upper_online;
    bool            yaw_running;
    bool            pitch_running;
    bool            fric_ready_to_fire;
    bool            vision_tracking;
    ns_robot_mode_t robot_mode;
} ns_feeder_in_t;

void ns_feeder_init(ns_feeder_t *f);
bool ns_feeder_on_can_rx(ns_feeder_t *f, const uint8_t data[8], uint32_t now_ms);

/* Step 250 Hz feeder control. Returns true if `out_tx` holds a 0x1FF frame to transmit. */
bool ns_feeder_step(ns_feeder_t *f,
                    const ns_feeder_in_t *in,
                    ns_can_frame_t *out_tx);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_FEEDER_H_ */
