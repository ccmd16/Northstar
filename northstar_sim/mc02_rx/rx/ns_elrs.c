#include "ns_elrs.h"
#include "crsf.h"

_Static_assert(NS_ELRS_CHANNELS == CRSF_CHANNEL_COUNT, "CRSF channel count");
_Static_assert(NS_ELRS_CAPACITY == CRSF_FRAME_SIZE_MAX, "CRSF frame size");

/* A UART fault or queue loss breaks byte continuity. Keep the last values
 * for diagnosis, but require new, independent evidence of both streams. */
void ns_elrs_discontinuity(NsElrs *s) {
    s->used = s->rc_recent = s->link_recent = 0;
}

static void decode(NsElrs *s, uint8_t type, const uint8_t *payload, uint32_t ms) {
    NsElrsSample *d = &s->data;
    if (type == CRSF_FRAME_TYPE_CHN) {
        crsf_frame_channels_t v;
        crsf_parse_payload_channels(payload, &v);
        for (unsigned i = 0; i < NS_ELRS_CHANNELS; ++i) d->raw[i] = v.channels[i];
        ++d->rc_count;
        s->rc_ms = ms;
        s->have_rc = s->rc_recent = 1;
    } else if (type == CRSF_FRAME_TYPE_LNK) {
        crsf_frame_link_stats_t v;
        crsf_parse_payload_link_stats(payload, &v);
        if (v.link_quality_percentage_uplink > 100) {
            s->link_recent = 0;
            return;
        }
        d->lq = v.link_quality_percentage_uplink;
        /* The on-wire magnitudes can exceed the library's signed int8 range. */
        d->rssi1_dbm = -(int32_t)payload[0];
        d->rssi2_dbm = -(int32_t)payload[1];
        d->snr_db = v.snr_uplink_db;
        ++d->link_count;
        s->link_ms = ms;
        s->have_link = s->link_recent = 1;
    }
}

/* ExpressLRS serial output starts with C8. Keep the next possible sync on
 * corruption, including when a truncated packet swallowed a new header. */
static void discard(NsElrs *s, unsigned n) {
    while (n < s->used && s->buf[n] != CRSF_ADDRESS_FC) ++n;
    s->used -= n;
    memmove(s->buf, s->buf + n, s->used);
}

void ns_elrs_byte(NsElrs *s, uint8_t byte, uint32_t ms) {
    ++s->data.bytes;
    if (s->used && ms - s->last_byte_ms > 3u) {
        ++s->data.length_bad;
        s->used = 0;
    }
    s->last_byte_ms = ms;
    if (!s->used && byte != CRSF_ADDRESS_FC) return;
    s->buf[s->used++] = byte;
    while (s->used >= 2) {
        unsigned size = s->buf[1] + 2u;
        if (size < CRSF_HEADER_SIZE || size > sizeof(s->buf)) {
            ++s->data.length_bad;
            discard(s, 1);
            continue;
        }
        if (s->used < 3) return;
        uint8_t type = s->buf[2];
        /* Accept the optional extra ELRS status byte, but never interpret
         * it as permission to arm. CRC must cover the entire frame. */
        if ((type == CRSF_FRAME_TYPE_CHN && size != CRSF_FRAME_SIZE_CHN &&
             size != CRSF_FRAME_SIZE_CHN + 1u) ||
            (type == CRSF_FRAME_TYPE_LNK && size != CRSF_FRAME_SIZE_LNK)) {
            ++s->data.length_bad;
            discard(s, 1);
            continue;
        }
        if (s->used < size) return;
        if (crsf_crc8(s->buf + 2, (uint8_t)(size - 3)) != s->buf[size - 1]) {
            ++s->data.crc_bad;
            discard(s, 1);
            continue;
        }
        decode(s, type, s->buf + 3, ms);
        discard(s, size);
    }
}

void ns_elrs_snapshot(NsElrs *s, uint32_t ms, NsElrsSample *out) {
    *out = s->data;
    out->age_ms = s->have_rc ? ms - s->rc_ms : UINT32_MAX;
    out->link_age_ms = s->have_link ? ms - s->link_ms : UINT32_MAX;
    if (out->age_ms >= NS_ELRS_RC_MS) s->rc_recent = 0;
    if (out->link_age_ms >= NS_ELRS_LINK_MS) s->link_recent = 0;
    out->fresh = out->uart_ready && s->rc_recent;
    out->link_known = out->uart_ready && s->link_recent;
    out->link_ok = out->link_known && out->lq > 0;
}
