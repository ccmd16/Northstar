#ifndef NS_ELRS_H
#define NS_ELRS_H

#include <stdint.h>

/* Serial observation only. No switch assignment or control/arming API. */
enum {
    NS_ELRS_CHANNELS = 16,
    NS_ELRS_RC_MS = 100,
    NS_ELRS_LINK_MS = 1000,
    NS_ELRS_CAPACITY = 64
};

/* All fields are 32-bit SWD words. Channels are last received CRSF ticks,
 * not a drive request. Statistics may be absent on some receivers. */
typedef struct {
    uint32_t uart_ready, baud, bytes, uart_errors, dropped, crc_bad, length_bad;
    uint32_t rc_count, age_ms, fresh, link_count, link_age_ms, link_known, link_ok;
    uint32_t lq;
    int32_t rssi1_dbm, rssi2_dbm, snr_db;
    uint32_t raw[NS_ELRS_CHANNELS];
} NsElrsSample;

typedef struct {
    NsElrsSample data;
    uint32_t last_byte_ms, rc_ms, link_ms;
    uint8_t buf[NS_ELRS_CAPACITY], used;
    uint8_t have_rc, have_link, rc_recent, link_recent;
} NsElrs;

void ns_elrs_byte(NsElrs *s, uint8_t byte, uint32_t stamp_ms);
void ns_elrs_discontinuity(NsElrs *s);
void ns_elrs_snapshot(NsElrs *s, uint32_t now_ms, NsElrsSample *sample);
#endif
