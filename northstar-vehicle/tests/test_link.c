#include "mc02_link.h"
#include "northstar/ns_upper_diag.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d check failed: %s\n", __FILE__, __LINE__, #expr); exit(1); \
} } while (0)

typedef struct {
    nsl_upper upper;
    uint32_t ms, writes, saves, reads, delay;
    uint16_t master;
    uint8_t id, mode, state, poles, bus;
    bool occupied, lose_save, lose_write, bus_error, old_alive, wrong_master;
    bool miss_wheel, duplicate, fail_readback, moving_on_commit, bad_status;
    bool bad_gear, skip_status;
    int16_t rpm;
} simulation;

static simulation sim;
static nsl_io io;
static nsl_parser at_upper;
static uint8_t wire[NSL_SIZE];
static unsigned available;
static bool drop, corrupt, can_send;

static void wheel(uint8_t bus, uint8_t id, int16_t rpm) {
    nsl_can f = {.id = (uint16_t)(0x200 + id), .dlc = 8,
                 .bytes = {0x12, id, (uint8_t)((uint16_t)rpm >> 8), (uint8_t)rpm}};
    nsl_observe(&sim.upper, bus, &f, sim.ms);
}

static void advance(void *ctx, uint32_t amount) {
    CHECK(ctx == &sim);
    for (uint32_t i = 0; i < amount; i++) {
        sim.ms++;
        wheel(1, 1, sim.rpm);
        if (!sim.miss_wheel)
            wheel(1, 2, 0);
    }
}

static uint32_t now(void *ctx) {
    return ((simulation *)ctx)->ms;
}

static nsl_status exchange(void *ctx, uint8_t bus, const nsl_can *tx, nsl_can *rx) {
    CHECK(ctx == &sim && nsl_allowed(tx) && tx->id == 0x7ff);
    const uint8_t *q = tx->bytes;
    advance(ctx, sim.delay);
    if (bus != sim.bus)
        return NSL_NO_REPLY;
    *rx = *tx;
    rx->id = sim.master;
    rx->dlc = 8;
    if (q[2] == 0x33) {
        sim.reads++;
        if (q[0] == 3 && sim.bus_error)
            return NSL_BUS_ERROR;
        if (q[0] == 3 && sim.moving_on_commit)
            sim.rpm = 20;
        if (sim.fail_readback && sim.saves)
            return NSL_NO_REPLY;
        if (q[0] != sim.id && !(q[0] == 3 && sim.occupied) && !(sim.writes && sim.old_alive))
            return NSL_NO_REPLY;
        if (sim.duplicate)
            return NSL_CONFLICT;
        switch (q[3]) {
            case 8: rx->bytes[4] = q[0]; break;
            case 7:
                nsl_put16(rx->bytes + 4, sim.master);
                if (sim.wrong_master)
                    rx->id ++;
                break;
            case 10: rx->bytes[4] = sim.mode; break;
            case 16: rx->bytes[4] = sim.poles; break;
            case 20:
                rx->bytes[6] = sim.bad_gear ? 0x10 : 0x20;
                rx->bytes[7] = 0x41;
                break;
            default: CHECK(0);
        }
    } else if (q[2] == 0xcc) {
        CHECK(q[0] == sim.id && tx->dlc == 4);
        if (sim.skip_status)
            return NSL_NO_REPLY;
        const uint8_t state[] = {(uint8_t)(sim.id | sim.state << 4), 0x8a, 0x40,
                                 sim.bad_status ? 0x50 : 0x7f, 0xf8, 0, 25, 24};
        memcpy(rx->bytes, state, 8);
    } else if (q[2] == 0x55) {
        CHECK(q[0] == sim.id && sim.id != 3 && q[3] == 8 && q[4] == 3 && !sim.writes);
        sim.writes++;
        sim.id = 3;
        rx->bytes[0] = 3;
        if (sim.lose_write)
            return NSL_NO_REPLY;
    } else {
        CHECK(q[2] == 0xaa && q[0] == 3 && sim.id == 3 && sim.writes == 1 && !sim.saves);
        sim.saves++;
        rx->dlc = 4;
        if (sim.lose_save)
            return NSL_NO_REPLY;
    }
    return NSL_OK;
}

static void reset(void) {
    sim = (simulation){.id = 2, .master = 2, .mode = 1, .bus = 1, .poles = 14, .delay = 4};
    io = (nsl_io){&sim, now, exchange, advance};
    at_upper = (nsl_parser){0};
    available = 0;
    drop = corrupt = false;
    can_send = true;
    advance(&sim, 50);
}

/* Mock the UART boundary only. Both ends run their real framers. */
bool mc02_link_send(const uint8_t data[NSL_SIZE]) {
    if (!can_send)
        return false;
    nsl_msg q, a;
    for (int i = 0; i < NSL_SIZE; i++)
        CHECK(nsl_feed(&at_upper, data[i], sim.ms, &q) == (i == NSL_SIZE - 1));
    CHECK(nsl_handle(&sim.upper, &io, &q, &a));
    nsl_encode(&a, wire);
    if (corrupt)
        wire[8] ^= 1;
    available = drop ? 0 : NSL_SIZE;
    return true;
}

int mc02_link_read(uint8_t *b) {
    if (!available)
        return 0;
    *b = wire[NSL_SIZE - available--];
    return 1;
}

static nsl_msg request(uint8_t op, uint8_t id) {
    return (nsl_msg){.seq = 0x1234, .op = op, .bus = 1, .data = {id}};
}

static nsl_msg run(nsl_msg q, nsl_status expected) {
    mc02_lower_link link = {0};
    nsl_msg a = {0};
    CHECK(mc02_lower_start(&link, &q, sim.ms));
    CHECK(!mc02_lower_start(&link, &q, sim.ms));
    CHECK(mc02_lower_poll(&link, sim.ms, &a) == NSL_PENDING);
    CHECK(mc02_lower_poll(&link, sim.ms, &a) == NSL_RECEIVED);
    CHECK(a.status == expected && a.seq == q.seq && a.bus == q.bus && a.op == (q.op | NSL_REPLY));
    return a;
}

static nsl_msg prepare(void) {
    nsl_msg p = run(request(NSL_PREPARE, sim.id), NSL_OK);
    CHECK(p.data[0] == sim.id && p.data[1] == 3 && nsl_u16(p.data + 2) == sim.master);
    CHECK(nsl_u16(p.data + 4) && !sim.writes && !sim.saves);
    p.op = NSL_COMMIT;
    p.seq++;
    return p;
}

static void framing(void) {
    reset();
    const uint8_t gold[NSL_SIZE] = {0x4e, 0x53, 1, 1, 0x34, 0x12, 1, 0, 2, 0, 0, 0, 0, 0, 0x80, 0x63};
    nsl_msg q = request(NSL_WHEEL, 2), read;
    uint8_t b[NSL_SIZE];
    nsl_encode(&q, b);
    CHECK(!memcmp(b, gold, NSL_SIZE));
    for (unsigned bit = 0; bit < NSL_SIZE * 8; bit++) {
        nsl_parser p = {0};
        const char text[] = "U2_RS485 Test!\nNS";
        for (int i = 0; text[i]; ++i)
            CHECK(!nsl_feed(&p, (uint8_t)text[i], 0, &read));
        for (unsigned i = 0; i < NSL_SIZE; ++i) {
            uint8_t bad = b[i] ^ (i == bit / 8 ? 1u << (bit % 8) : 0);
            CHECK(!nsl_feed(&p, bad, 0, &read));
        }
        for (unsigned i = 0; i < NSL_SIZE; ++i)
            CHECK(nsl_feed(&p, b[i], 1, &read) == (i == NSL_SIZE - 1));
        CHECK(read.seq == q.seq && read.data[0] == 2);
    }
    for (int cut = 1; cut < NSL_SIZE; cut++) {
        nsl_parser p = {0};
        for (int i = 0; i < NSL_SIZE; ++i)
            CHECK(!nsl_feed(&p, b[i], i < cut ? 0 : 31, &read));
    }
    nsl_client c = {0};
    CHECK(nsl_begin(&c, &q, UINT32_MAX - 2, b));
    for (unsigned k = 0; k < 5; k++) {
        nsl_msg a = q;
        a.op |= NSL_REPLY;
        if (k == 0) a.seq++;
        if (k == 1) a.bus++;
        if (k == 2) a.data[0]--;
        if (k == 3) a.op = NSL_PITCH | NSL_REPLY;
        if (k == 4) a.op = q.op;
        nsl_encode(&a, b);
        for (int i = 0; i < NSL_SIZE; ++i)
            CHECK(!nsl_receive(&c, b[i], 0, &read));
    }
    CHECK(!nsl_timeout(&c, NSL_TIMEOUT_MS - 4));
    CHECK(nsl_timeout(&c, NSL_TIMEOUT_MS - 3));
    for (int k = 0; k < 3; k++) {
        reset();
        corrupt = k == 0;
        drop = k == 1;
        can_send = k != 2;
        mc02_lower_link l = {0};
        CHECK(mc02_lower_start(&l, &q, 5));
        CHECK(mc02_lower_poll(&l, 5, &read) == NSL_PENDING);
        CHECK(mc02_lower_poll(&l, 8, &read) == NSL_PENDING);
        CHECK(mc02_lower_poll(&l, 505, &read) == NSL_TIMED_OUT);
    }
}

static void wheels(void) {
    reset();
    for (uint8_t i = 1; i <= 2; i++) {
        nsl_msg a = run(request(NSL_WHEEL, i), NSL_OK);
        CHECK(a.data[0] == i && nsl_u16(a.data + 2) == 0x1200u + i && !nsl_u16(a.data + 4));
    }
    nsl_msg q = request(NSL_WHEEL, 1);
    wheel(1, 1, -300);
    CHECK((int16_t)nsl_u16(run(q, NSL_OK).data + 4) == -300);
    run(request(NSL_WHEEL, 3), NSL_NO_REPLY);
    q.bus = 2;
    run(q, NSL_NO_REPLY);
    wheel(2, 1, 12);
    run(q, NSL_STALE);
    sim.ms += 26;
    run(request(NSL_WHEEL, 2), NSL_STALE);
    nsl_can bad = {.id = 0x201, .dlc = 8, .bytes = {32}};
    nsl_observe(&sim.upper, 2, &bad, sim.ms);
    run(q, NSL_NO_REPLY);
    nsl_can feeder = {.id = 0x207, .dlc = 8};
    nsl_observe(&sim.upper, 1, &feeder, sim.ms);
    run(request(NSL_WHEEL, 1), NSL_CONFLICT);
    run(request(NSL_PREPARE, 2), NSL_CONFLICT);
    CHECK(!sim.writes && !sim.saves);
    for (uint16_t id = 0x201; id <= 0x208; ++id) {
        reset();
        nsl_can collision = {.id = id, .dlc = 8, .bytes = {3, 0, 0x33, 8, 3}};
        nsl_observe(&sim.upper, 1, &collision, sim.ms);
        run(request(NSL_PREPARE, 2), NSL_CONFLICT);
        CHECK(!sim.writes && !sim.saves);
    }
}

static void identity(void) {
    reset();
    nsl_msg q = request(NSL_PITCH, 2);
    nsl_msg a = run(q, NSL_OK);
    CHECK(nsl_u16(a.data + 2) == 2 && a.data[4] == 1 && a.data[5] == 1);
    sim.master = 0;
    CHECK(nsl_u16(run(q, NSL_OK).data + 2) == 0);
    q.bus = 3;
    run(q, NSL_NO_REPLY);
    sim.bus = 3;
    sim.master = 0x13;
    CHECK(nsl_u16(run(q, NSL_OK).data + 2) == 0x13);
    sim.bad_gear = true;
    run(q, NSL_CONFLICT);
    sim.bad_gear = false;
    sim.poles = 13;
    run(q, NSL_CONFLICT);
    sim.poles = 14;
    sim.wrong_master = true;
    run(q, NSL_CONFLICT);
    sim.wrong_master = false;
    sim.duplicate = true;
    run(q, NSL_CONFLICT);
    sim.duplicate = false;
    sim.skip_status = true;
    run(q, NSL_NO_REPLY);
    CHECK(!sim.writes && !sim.saves);
    nsl_can bad = {.id = 0x7ff, .dlc = 8, .bytes = {2, 0, 0x55, 8, 3}};
    CHECK(nsl_allowed(&bad));
    for (unsigned i = 0; i < 2048; ++i) {
        bad.id = (uint16_t)i;
        CHECK(nsl_allowed(&bad) == (i == 0x7ff));
    }
    for (unsigned i = 0; i < 256; ++i) {
        bad.bytes[3] = (uint8_t)i;
        CHECK(nsl_allowed(&bad) == (i == 8));
    }
    bad.bytes[3] = 8;
    for (unsigned i = 0; i < 256; ++i) {
        bad.bytes[4] = (uint8_t)i;
        CHECK(nsl_allowed(&bad) == (i == 3));
    }
    bad = (nsl_can){.id = 0x7ff, .dlc = 8, .bytes = {2, 0, 0x33, 8}};
    nsl_can unrelated = bad;
    unrelated.id = 0x202;
    CHECK(!nsl_matches(&bad, &unrelated));
    unrelated.id = 2;
    unrelated.bytes[3] = 7;
    CHECK(!nsl_matches(&bad, &unrelated));
}

static void commit(void) {
    reset();
    sim.ms = UINT32_MAX - 94;
    advance(&sim, 45);
    nsl_msg q = prepare();
    nsl_msg a = run(q, NSL_OK);
    CHECK(sim.id == 3 && sim.writes == 1 && sim.saves == 1);
    CHECK(a.data[0] == 3 && nsl_u16(a.data + 2) == 2 && a.data[5] == 3);
    run(q, NSL_EXPIRED);
    run(request(NSL_PITCH, 2), NSL_NO_REPLY);
    run(request(NSL_PITCH, 3), NSL_OK);
    CHECK(sim.writes == 1 && sim.saves == 1);
    reset();
    sim.id = 3;
    sim.master = 3;
    run(request(NSL_PREPARE, 3), NSL_ALREADY);
    CHECK(!sim.writes && !sim.saves);
    reset();
    sim.id = 1;
    sim.master = 0x13;
    q = prepare();
    drop = true;
    mc02_lower_link l = {0};
    CHECK(mc02_lower_start(&l, &q, sim.ms));
    CHECK(mc02_lower_poll(&l, sim.ms, &a) == NSL_PENDING);
    CHECK(mc02_lower_poll(&l, sim.ms + NSL_TIMEOUT_MS, &a) == NSL_TIMED_OUT);
    drop = false;
    run(q, NSL_EXPIRED);
    CHECK(sim.master == 0x13 && sim.writes == 1 && sim.saves == 1);
}

static void faults(void) {
    nsl_msg prep = request(NSL_PREPARE, 2);
    for (int i = 0; i < 7; i++) {
        reset();
        if (i == 0) sim.state = 1;
        if (i == 1) sim.state = 9;
        if (i == 2) sim.bad_status = true;
        if (i == 3) sim.mode = 2;
        if (i == 4) sim.rpm = 5;
        if (i == 5) sim.miss_wheel = true;
        if (i == 6) sim.moving_on_commit = true;
        advance(&sim, 50);
        run(prep, NSL_UNSAFE);
        CHECK(!sim.writes && !sim.saves);
    }
    reset();
    sim.occupied = true;
    run(prep, NSL_OCCUPIED);
    sim.occupied = false;
    sim.bus_error = true;
    run(prep, NSL_BUS_ERROR);
    CHECK(!sim.writes && !sim.saves);
    for (int i = 0; i < 8; i++) {
        reset();
        nsl_msg q = prepare();
        if (i == 0) q.seq++;
        if (i == 1) q.data[4] ^= 4;
        if (i == 2) q.bus = 2;
        if (i == 3) advance(&sim, NSL_PREPARE_MS);
        if (i == 4) run(request(NSL_WHEEL, 1), NSL_OK);
        if (i == 5) sim.master = 10;
        if (i == 6) sim.occupied = true;
        if (i == 7) sim.state = 1;
        run(q, i == 6 ? NSL_OCCUPIED : i == 7 ? NSL_UNSAFE : NSL_EXPIRED);
        CHECK(!sim.writes && !sim.saves);
    }
    for (int i = 0; i < 4; i++) {
        reset();
        nsl_msg q = prepare();
        sim.lose_write = i == 0;
        sim.old_alive = i == 1;
        sim.lose_save = i == 2;
        sim.fail_readback = i == 3;
        run(q, NSL_UNVERIFIED);
        run(q, NSL_EXPIRED);
        CHECK(sim.writes == 1 && sim.saves == (unsigned)(i >= 2));
    }
    reset();
    nsl_msg bad = prep, a;
    bad.data[1] = 9;
    CHECK(nsl_handle(&sim.upper, &io, &bad, &a) && a.status == NSL_BAD_REQUEST);
    bad.op = 0x55;
    CHECK(nsl_handle(&sim.upper, &io, &bad, &a) && a.status == NSL_BAD_REQUEST);
    bad.op = NSL_REPLY;
    CHECK(!nsl_handle(&sim.upper, &io, &bad, &a));
    CHECK(!sim.writes && !sim.saves && !sim.reads);
}

int main(int argc, char **argv) {
    CHECK(argc == 2);
    if (!strcmp(argv[1], "framing")) framing();
    else if (!strcmp(argv[1], "wheels")) wheels();
    else if (!strcmp(argv[1], "identity")) identity();
    else if (!strcmp(argv[1], "commit")) commit();
    else if (!strcmp(argv[1], "faults")) faults();
    else CHECK(0);
    printf("PASS %s (simulated)\n", argv[1]);
    return 0;
}
