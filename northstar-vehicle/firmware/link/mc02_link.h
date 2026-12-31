#ifndef NS_MC02_LINK_H
#define NS_MC02_LINK_H

#include "northstar/ns_link.h"

bool mc02_link_open(void);
bool mc02_link_send(const uint8_t bytes[NSL_SIZE]);
/* Return -1 on UART error, 0 if empty, +1 on success. */
int mc02_link_read(uint8_t *b);

typedef struct {
    nsl_client client;
    uint8_t tx[NSL_SIZE];
    bool waiting_tx;
} mc02_lower_link;

typedef enum {
    NSL_PENDING, NSL_RECEIVED, NSL_TIMED_OUT
} mc02_result;

bool mc02_lower_start(mc02_lower_link *link, const nsl_msg *q, uint32_t ms);
mc02_result mc02_lower_poll(mc02_lower_link *link, uint32_t ms, nsl_msg *reply);

#endif
