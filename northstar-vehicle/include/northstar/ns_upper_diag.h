#ifndef NORTHSTAR_NS_UPPER_DIAG_H
#define NORTHSTAR_NS_UPPER_DIAG_H

#include "northstar/ns_link.h"

typedef struct {
    uint16_t id;
    uint8_t dlc;
    uint8_t bytes[8];
} nsl_can;

typedef struct {
    uint32_t last, still_since;
    uint16_t angle;
    int16_t rpm;
    uint8_t samples;
} nsl_wheel;

typedef struct {
    nsl_wheel wheel[NSL_BUSES][4];
    bool foreign_bus;
    bool prepared;
    bool write_attempted;
    uint32_t issued_at;
    uint16_t nonce;
    nsl_msg proposal;
} nsl_upper;

/* All time sources use the same wrapping millisecond tick.
 * exchange must keep calling nsl_observe for all buses. NSL_NO_REPLY means
 * a successfully transmitted query with a clean, empty receive window.
 * A lost frame, multiple register responders or a bus error is NOT silence. */
typedef struct {
    void *ctx;
    uint32_t (*now)(void *ctx);
    nsl_status (*exchange)(void *ctx, uint8_t bus, const nsl_can *tx, nsl_can *rx);
    void (*wait_ms)(void *ctx, uint32_t ms);
} nsl_io;

void nsl_observe(nsl_upper *s, uint8_t bus, const nsl_can *frame, uint32_t now);
bool nsl_matches(const nsl_can *query, const nsl_can *rx);
bool nsl_allowed(const nsl_can *tx);
bool nsl_handle(nsl_upper *s, const nsl_io *io, const nsl_msg *q, nsl_msg *reply);

#endif
