#ifndef STM32_PLAY_FEEDER_CTRL_H
#define STM32_PLAY_FEEDER_CTRL_H

#include "main.h"
#include "rc_dbus.h"
#include "robot_mode.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FEEDER_CAN_RX_ID       0x205U
#define FEEDER_CAN_TX_ID       0x1FFU
#define FEEDER_TX_BUFFER       FDCAN_TX_BUFFER1
#define FEEDER_CONTROL_MS      4U
#define FEEDER_TIMEOUT_MS      100U
#define FEEDER_COUNTS          8192

enum {
    FEED_NORMAL       = 0U,
    FEED_WAIT_REVERSE = 1U,
    FEED_REVERSING    = 2U,
    FEED_WAIT_FORWARD = 3U
};

typedef struct {
    uint32_t frames;
    uint32_t last_ms;
    uint32_t unstable_ms;
    uint32_t bad;
    uint32_t conflicts;
    uint32_t conflict_ms;
    int      angle;
    int      rpm;
    int      current;
    int      min_current;
    int      max_current;
    int      cmd;
    int      target;
    int      position;
    float    filtered;
    float    integral;
    uint32_t start_ms;
    uint32_t sent_ms;
    uint32_t window_ms;
    uint32_t progress_ms;
    int      goal;
    int      window_pos;
    uint8_t  ready;
    uint8_t  pending;
    uint8_t  tail;
    uint8_t  starting;
    uint8_t  cancelling;
    uint8_t  recovery;
    uint8_t  retries;
    uint8_t  braking;
    uint32_t normal_since_ms;
    int32_t  reverse_pos;
    uint32_t unload_ms;
    int      unload_rpm;
    int      peak_cmd;
    int      last_select;
    int      last_goal;
    const char *fault;
} feeder_state_t;

extern feeder_state_t g_feeder;

void Feeder_Init(void);
void Feeder_OnCanRx(const uint8_t data[8], uint32_t now_ms);
void Feeder_Update(FDCAN_HandleTypeDef *can1,
                   uint32_t now_ms,
                   robot_mode_t rmode,
                   int chassis_drive_ok,
                   int pitch_running,
                   int vision_tracking,
                   int bus_off);

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_FEEDER_CTRL_H */
