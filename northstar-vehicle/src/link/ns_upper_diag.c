#include "northstar/ns_upper_diag.h"
#include <string.h>

enum {
    WHEEL_MAX_AGE = 25, STOP_TIME = 30, MIN_SAMPLES = 5,
    DM_READ = 0x33, DM_WRITE = 0x55, DM_SAVE = 0xaa, DM_STATUS = 0xcc,
    RID_MASTER = 7, RID_ID = 8, RID_MODE = 10, RID_POLES = 16, RID_GEAR = 20
};

typedef struct {
    uint16_t master;
    uint8_t mode, state;
    bool idle;
} pitch_info;

static uint32_t u32(const uint8_t *b) {
    return nsl_u16(b) | ((uint32_t)nsl_u16(b + 2) << 16);
}

void nsl_observe(nsl_upper *s, uint8_t bus, const nsl_can *f, uint32_t now) {
    if (!bus || bus > NSL_BUSES)
        return;
    /* A register reply mapped to a DJI feedback ID must not be interpreted
     * as a missing DM drive or a real wheel. Reject concurrent programmers. */
    const uint8_t *d = f->bytes;
    bool dji_overlap = f->id >= 0x201 && f->id <= 0x208 && f->dlc >= 4 &&
                       d[0] >= 1 && d[0] <= 8 && d[1] == 0 &&
                       (d[2] == DM_READ || d[2] == DM_WRITE || d[2] == DM_SAVE);
    if (dji_overlap || f->id == 0x207 || f->id == 0x200 || f->id == 0x1ff || f->id == 0x7ff) {
        s->foreign_bus = true;
        return;
    }
    if (f->id < 0x201 || f->id > 0x204)
        return;
    nsl_wheel *w = &s->wheel[bus - 1][f->id - 0x201];
    if (f->dlc != 8 || d[0] >= 32) {
        w->samples = 0;
        return;
    }
    uint16_t angle = (uint16_t)((d[0] << 8) | d[1]);
    int16_t rpm = (int16_t)((d[2] << 8) | d[3]);
    if (now - w->last > WHEEL_MAX_AGE)
        w->samples = 0;
    if (!w->samples || rpm || w->rpm || angle != w->angle)
        w->still_since = now;
    if (w->samples < 255)
        ++w->samples;
    w->rpm = rpm;
    w->angle = angle;
    w->last = now;
}

static bool fresh(const nsl_wheel *w, uint32_t now) {
    return w->samples >= MIN_SAMPLES && now - w->last <= WHEEL_MAX_AGE;
}

static bool stopped(const nsl_upper *s, uint32_t now) {
    unsigned seen = 0;
    for (unsigned b = 0; b < NSL_BUSES; ++b) {
        for (unsigned k = 0; k < 4; ++k) {
            const nsl_wheel *w = &s->wheel[b][k];
            if (!w->samples || now - w->last > WHEEL_MAX_AGE)
                continue;
            if (k > 1 || (seen & (1u << k)) || !fresh(w, now) || w->rpm ||
                now - w->still_since < STOP_TIME)
                return false;
            seen |= 1u << k;
        }
    }
    return !s->foreign_bus && seen == 3;
}

/* Independent final filter at the physical CAN boundary. */
bool nsl_allowed(const nsl_can *tx) {
    const uint8_t *b = tx->bytes;
    if (tx->id != 0x7ff || b[0] < 1 || b[0] > 8 || b[1] != 0)
        return false;
    if (b[2] == DM_STATUS)
        return tx->dlc == 4 && b[3] == 0;
    if (tx->dlc != 8)
        return false;
    uint32_t arg = u32(b + 4);
    if (b[2] == DM_READ)
        return !arg && (b[3] == RID_MASTER || b[3] == RID_ID || b[3] == RID_MODE ||
                        b[3] == RID_POLES || b[3] == RID_GEAR);
    if (b[2] == DM_WRITE)
        return b[0] != NSL_P_TARGET && b[3] == RID_ID && arg == NSL_P_TARGET;
    return b[2] == DM_SAVE && b[0] == NSL_P_TARGET && b[3] == 1 && !arg;
}

bool nsl_matches(const nsl_can *tx, const nsl_can *rx) {
    const uint8_t *q = tx->bytes, *a = rx->bytes;
    if (rx->id >= 0x7ff || (rx->id >= 0x200 && rx->id <= 0x208))
        return false;
    if (q[2] == DM_STATUS)
        return rx->dlc == 8 && (a[0] & 15) == q[0];
    if (rx->dlc != 8 && !(q[2] == DM_SAVE && rx->dlc == 4))
        return false;
    return (a[0] == q[0] || (q[2] == DM_WRITE && a[0] == NSL_P_TARGET)) &&
           a[1] == 0 && a[2] == q[2] && a[3] == q[3];
}

static nsl_status ask(const nsl_io *io, uint8_t bus, uint8_t id, uint8_t op,
                      uint8_t rid, nsl_can *rx) {
    nsl_can tx = {.id = 0x7ff, .dlc = op == DM_STATUS ? 4 : 8,
                  .bytes = {id, 0, op, rid, op == DM_WRITE ? NSL_P_TARGET : 0}};
    if (!nsl_allowed(&tx))
        return NSL_BAD_REQUEST;
    nsl_status r = io->exchange(io->ctx, bus, &tx, rx);
    if (r != NSL_OK)
        return r;
    return nsl_matches(&tx, rx) ? NSL_OK : NSL_CONFLICT;
}

static nsl_status identify(const nsl_io *io, uint8_t bus, uint8_t id, pitch_info *info) {
    static const uint8_t regs[] = {RID_ID, RID_MASTER, RID_MODE, RID_POLES, RID_GEAR};
    nsl_can rx;
    for (unsigned i = 0; i < sizeof regs; i++) {
        nsl_status r = ask(io, bus, id, DM_READ, regs[i], &rx);
        if (r != NSL_OK)
            return r;
        uint32_t v = u32(rx.bytes + 4);
        if (i == 0)
            info->master = rx.id;
        if (info->master != rx.id)
            return NSL_CONFLICT;
        switch (regs[i]) {
            case RID_ID:
                if (v != id)
                    return NSL_CONFLICT;
                break;
            case RID_MASTER:
                if (v != info->master)
                    return NSL_CONFLICT;
                break;
            case RID_MODE:
                if (v < 1 || v > 4)
                    return NSL_CONFLICT;
                info->mode = (uint8_t)v;
                break;
            case RID_POLES:
                if (v != 14)
                    return NSL_CONFLICT;
                break;
            case RID_GEAR:
                if (v != 0x41200000u) /* binary32 10.0 */
                    return NSL_CONFLICT;
                break;
        }
    }
    nsl_status r = ask(io, bus, id, DM_STATUS, 0, &rx);
    if (r != NSL_OK)
        return r;
    if (rx.id != info->master)
        return NSL_CONFLICT;
    const uint8_t *d = rx.bytes;
    int vel = (d[3] << 4) | (d[4] >> 4);
    int torque = ((d[4] & 15) << 8) | d[5];
    info->state = d[0] >> 4;
    info->idle = !info->state && vel > 2030 && vel < 2066 && torque > 2008 && torque < 2088;
    return NSL_OK;
}

static nsl_status vacant(const nsl_io *io, uint8_t bus, uint8_t id) {
    nsl_can rx;
    for (unsigned pass = 0; pass < 2; ++pass) {
        nsl_status r = ask(io, bus, id, DM_READ, RID_ID, &rx);
        if (r == NSL_OK)
            return NSL_OCCUPIED;
        if (r != NSL_NO_REPLY)
            return r;
    }
    return NSL_OK;
}

static void describe(uint8_t *out, uint8_t id, const pitch_info *p) {
    out[0] = id;
    out[1] = p->state;
    nsl_put16(out + 2, p->master);
    out[4] = p->mode;
    out[5] = p->idle ? 1 : 0;
}

static nsl_status change_id(nsl_upper *s, const nsl_io *io, const nsl_msg *q,
                            const pitch_info *before, uint8_t *out) {
    uint8_t bus = q->bus, old = q->data[0];
    nsl_can rx;
    pitch_info after;
    /* A lost reply after this point may mean the drive has already changed.
     * Never retry a write/save automatically or guess at the drive address. */
    s->write_attempted = true;
    if (ask(io, bus, old, DM_WRITE, RID_ID, &rx) != NSL_OK ||
        rx.id != before->master || u32(rx.bytes + 4) != NSL_P_TARGET)
        return NSL_UNVERIFIED;
    if (identify(io, bus, NSL_P_TARGET, &after) != NSL_OK ||
        after.master != before->master || after.mode != before->mode || !after.idle ||
        vacant(io, bus, old) != NSL_OK || !stopped(s, io->now(io->ctx)))
        return NSL_UNVERIFIED;
    nsl_status saved = ask(io, bus, NSL_P_TARGET, DM_SAVE, 1, &rx);
    io->wait_ms(io->ctx, 60);
    if (saved != NSL_OK || rx.id != before->master ||
        identify(io, bus, NSL_P_TARGET, &after) != NSL_OK ||
        after.master != before->master || after.mode != before->mode || !after.idle ||
        s->foreign_bus)
        return NSL_UNVERIFIED;
    describe(out, NSL_P_TARGET, &after);
    out[5] |= 2;
    return NSL_OK;
}

static nsl_status dispatch(nsl_upper *s, const nsl_io *io, const nsl_msg *q, nsl_msg *a) {
    uint32_t now = io->now(io->ctx);
    uint8_t id = q->data[0];
    bool armed = s->prepared;
    s->prepared = false; /* Only the immediately following request may confirm. */
    if (!nsl_valid_request(q))
        return NSL_BAD_REQUEST;
    if (s->foreign_bus)
        return NSL_CONFLICT;
    if (q->op == NSL_WHEEL) {
        const nsl_wheel *w = &s->wheel[q->bus - 1][id - 1];
        if (!fresh(w, now))
            return w->samples ? NSL_STALE : NSL_NO_REPLY;
        a->data[1] = (uint8_t)(now - w->last);
        nsl_put16(a->data + 2, w->angle);
        nsl_put16(a->data + 4, (uint16_t)w->rpm);
        return NSL_OK;
    }
    if (q->op == NSL_COMMIT &&
        (!armed || now - s->issued_at >= NSL_PREPARE_MS ||
         (uint16_t)(s->proposal.seq + 1) != q->seq || s->proposal.bus != q->bus ||
         memcmp(q->data, s->proposal.data, 6)))
        return NSL_EXPIRED;
    if (q->op != NSL_PITCH && s->write_attempted)
        return NSL_UNVERIFIED;
    pitch_info pitch = {0};
    nsl_status r = identify(io, q->bus, id, &pitch);
    if (r != NSL_OK)
        return r;
    if (s->foreign_bus)
        return NSL_CONFLICT;
    if (q->op == NSL_PITCH || id == NSL_P_TARGET) {
        describe(a->data, id, &pitch);
        return q->op == NSL_PITCH ? NSL_OK : NSL_ALREADY;
    }
    if (!pitch.idle || pitch.mode != 1 || !stopped(s, io->now(io->ctx)))
        return NSL_UNSAFE;
    r = vacant(io, q->bus, NSL_P_TARGET);
    if (r != NSL_OK)
        return r;
    /* A fresh status sample after the empty windows also proves that
     * the selected bus and the original responder are still alive. */
    pitch_info latest = {0};
    r = identify(io, q->bus, id, &latest);
    if (r != NSL_OK)
        return r;
    now = io->now(io->ctx);
    if (latest.master != pitch.master || latest.mode != pitch.mode ||
        !latest.idle || !stopped(s, now))
        return NSL_UNSAFE;
    if (q->op == NSL_COMMIT) {
        if (now - s->issued_at >= NSL_PREPARE_MS || pitch.master != nsl_u16(q->data + 2))
            return NSL_EXPIRED;
        return change_id(s, io, q, &pitch, a->data);
    }
    a->data[1] = NSL_P_TARGET;
    nsl_put16(a->data + 2, pitch.master);
    s->nonce = (uint16_t)(s->nonce + 1u + (now & 0x7fffu));
    if (!s->nonce)
        ++s->nonce;
    nsl_put16(a->data + 4, s->nonce);
    s->proposal = *a;
    s->issued_at = now;
    s->prepared = true;
    return NSL_OK;
}

bool nsl_handle(nsl_upper *s, const nsl_io *io, const nsl_msg *q, nsl_msg *a) {
    if (q->op & NSL_REPLY)
        return false;
    *a = (nsl_msg){.seq = q->seq, .bus = q->bus, .op = (uint8_t)(q->op | NSL_REPLY),
                   .data = {q->data[0]}};
    a->status = (uint8_t)dispatch(s, io, q, a);
    return true;
}
