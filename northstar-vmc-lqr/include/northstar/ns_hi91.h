#ifndef NORTHSTAR_NS_HI91_H_
#define NORTHSTAR_NS_HI91_H_

#include <stdbool.h>
#include <stdint.h>

/* HiPNUC HI14R / HI91 binary packet parser (82 bytes, header 5A A5 4C 00, tag 0x91, CRC-16/XMODEM). */
typedef struct {
    uint32_t frames;       /* CRC-valid, decodable samples */
    uint32_t crc_errors;
    uint32_t rejected;     /* Gaps, malformed frames, invalid samples or timing */
    uint32_t sensor_ms;
    uint32_t rx_ms;        /* Local arrival time of the frame's last byte */
    uint16_t status;
    float rpy_deg[3];      /* Native module axes [roll, pitch, yaw] in deg */
    float gyro_dps[3];     /* Native module axes [gx, gy, gz] in deg/s */
    float accel_g[3];      /* Native module axes [ax, ay, az] in g */

    /* Private byte-stream and timing state */
    uint8_t raw[82];
    uint16_t crc;
    uint8_t used;
    bool have_time;
    bool progressing;
} ns_hi91_t;

void ns_hi91_feed(ns_hi91_t *s, uint8_t byte, uint32_t now_ms);
void ns_hi91_gap(ns_hi91_t *s);
bool ns_hi91_fresh(const ns_hi91_t *s, uint32_t now_ms);
/* HI14R uses bytes 1..2 as a 13-bit frame counter (0..8191), not a BAD_ATTITUDE bitmask. */
bool ns_hi91_fresh_hi14r(const ns_hi91_t *s, uint32_t now_ms);

#endif
