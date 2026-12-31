#include "northstar/ns_link.h"
#include <string.h>

/* CRC-16/CCITT-FALSE. The two CRC bytes, like all link integers, are little endian. */
static uint16_t crc16(const uint8_t *b, size_t n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)*b++ << 8;
        for (unsigned k = 0; k < 8; ++k)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

void nsl_encode(const nsl_msg *m, uint8_t out[NSL_SIZE]) {
    out[0] = 'N';
    out[1] = 'S';
    out[2] = 1;
    out[3] = m->op;
    nsl_put16(out + 4, m->seq);
    out[6] = m->bus;
    out[7] = m->status;
    memcpy(out + 8, m->data, 6);
    nsl_put16(out + 14, crc16(out, 14));
}

bool nsl_feed(nsl_parser *s, uint8_t byte, uint32_t now, nsl_msg *m) {
    if (now - s->last_ms > NSL_GAP_MS)
        s->used = 0;
    s->last_ms = now;
    uint8_t *p = s->bytes;
    p[s->used++] = byte;
    if (s->used < NSL_SIZE)
        return false;
    if (p[0] != 'N' || p[1] != 'S' || p[2] != 1 || crc16(p, 14) != nsl_u16(p + 14)) {
        /* Keep the entire possible prefix of a following packet. */
        for (unsigned i = 1; i < NSL_SIZE; i++)
            p[i - 1] = p[i];
        --s->used;
        return false;
    }
    s->used = 0;
    m->op = p[3];
    m->seq = nsl_u16(p + 4);
    m->bus = p[6];
    m->status = p[7];
    memcpy(m->data, p + 8, 6);
    return true;
}

bool nsl_valid_request(const nsl_msg *q) {
    if (q->bus < 1 || q->bus > NSL_BUSES || q->status || q->op < NSL_WHEEL || q->op > NSL_COMMIT)
        return false;
    if (!q->data[0] || q->data[0] > (q->op == NSL_WHEEL ? 4 : 8))
        return false;
    if (q->op == NSL_COMMIT)
        return q->data[0] != NSL_P_TARGET && q->data[1] == NSL_P_TARGET &&
               nsl_u16(q->data + 2) <= 0x7ff && nsl_u16(q->data + 4) != 0;
    for (int i = 1; i < 6; ++i)
        if (q->data[i] != 0)
            return false;
    return true;
}

bool nsl_begin(nsl_client *c, const nsl_msg *q, uint32_t now, uint8_t out[NSL_SIZE]) {
    if (c->pending || !nsl_valid_request(q))
        return false;
    c->request = *q;
    c->pending = true;
    c->started = now;
    c->parser.used = 0;
    nsl_encode(q, out);
    return true;
}

bool nsl_timeout(nsl_client *c, uint32_t now) {
    if (!c->pending || now - c->started < NSL_TIMEOUT_MS)
        return false;
    c->pending = false;
    return true;
}

bool nsl_receive(nsl_client *c, uint8_t byte, uint32_t now, nsl_msg *reply) {
    nsl_msg m;
    const nsl_msg *q = &c->request;
    if (!c->pending || nsl_timeout(c, now) || !nsl_feed(&c->parser, byte, now, &m))
        return false;
    if (m.op != (q->op | NSL_REPLY) || m.seq != q->seq || m.bus != q->bus ||
        m.status > NSL_ALREADY || m.data[0] != (q->op == NSL_COMMIT && m.status == NSL_OK
                                             ? NSL_P_TARGET : q->data[0]))
        return false;
    *reply = m;
    c->pending = false;
    return true;
}
