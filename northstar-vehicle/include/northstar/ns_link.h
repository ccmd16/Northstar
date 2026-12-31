#ifndef NORTHSTAR_NS_LINK_H
#define NORTHSTAR_NS_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Service-only link. No raw CAN tunnelling or motion commands. */
enum {
    NSL_SIZE = 16, NSL_REPLY = 0x80, NSL_GAP_MS = 30, NSL_TIMEOUT_MS = 500,
    NSL_PREPARE_MS = 1500, NSL_P_TARGET = 3, NSL_BUSES = 3
};

typedef enum {
    NSL_WHEEL = 1, NSL_PITCH, NSL_PREPARE, NSL_COMMIT
} nsl_op;

typedef enum {
    NSL_OK, NSL_BAD_REQUEST, NSL_NO_REPLY, NSL_STALE, NSL_CONFLICT,
    NSL_UNSAFE, NSL_OCCUPIED, NSL_EXPIRED, NSL_BUS_ERROR, NSL_UNVERIFIED, NSL_ALREADY
} nsl_status;

/* Logical fields only. Always serialize explicitly, never send a C struct. */
typedef struct {
    uint16_t seq;
    uint8_t op, bus, status;
    uint8_t data[6];
} nsl_msg;

typedef struct {
    uint32_t last_ms;
    uint8_t used, bytes[NSL_SIZE];
} nsl_parser;

static inline uint16_t nsl_u16(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static inline void nsl_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void nsl_encode(const nsl_msg *m, uint8_t out[NSL_SIZE]);
bool nsl_feed(nsl_parser *s, uint8_t byte, uint32_t now, nsl_msg *m);
bool nsl_valid_request(const nsl_msg *q);

/* One outstanding transaction. No automatic retries, especially after COMMIT. */
typedef struct {
    nsl_parser parser;
    nsl_msg request;
    uint32_t started;
    bool pending;
} nsl_client;

bool nsl_begin(nsl_client *c, const nsl_msg *q, uint32_t now, uint8_t out[NSL_SIZE]);
bool nsl_receive(nsl_client *c, uint8_t byte, uint32_t now, nsl_msg *reply);
bool nsl_timeout(nsl_client *c, uint32_t now);

#endif
