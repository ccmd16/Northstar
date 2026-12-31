#ifndef NORTHSTAR_NS_HI91_H_
#define NORTHSTAR_NS_HI91_H_

#include <stdbool.h>
#include <stdint.h>

/* Zero-initialize once. Feed and inspect from one context. No actuator output. */
typedef struct {
    uint32_t frames;       /* CRC-valid, decodable samples, including warnings. */
    uint32_t crc_errors;
    uint32_t rejected;     /* Gaps, malformed frames, invalid samples or timing. */
    uint32_t sensor_ms;
    uint32_t rx_ms;        /* Local arrival time of the frame's last byte. */
    uint16_t status;
    float rpy_deg[3];      /* Native module axes, no mounting correction. */
    float gyro_dps[3];
    float accel_g[3];

    /* Private byte-stream and timing state. */
    uint8_t raw[82];
    uint16_t crc;
    uint8_t used;
    bool have_time;
    bool progressing;
} ns_hi91_t;

void ns_hi91_feed(ns_hi91_t *s, uint8_t byte, uint32_t now_ms);
/* Call on UART errors or a dropped chunk. Retains the last sample for diagnostics. */
void ns_hi91_gap(ns_hi91_t *s);
/* Recent, advancing, converged attitude. Does not certify mounting or calibration. */
bool ns_hi91_fresh(const ns_hi91_t *s, uint32_t now_ms);

#endif
