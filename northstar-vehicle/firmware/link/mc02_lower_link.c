#include "mc02_link.h"

/* Poll from the lower foreground. Neither this file nor its port owns a CAN
 * peripheral. Do not wait for the upper board in the chassis control loop. */
bool mc02_lower_start(mc02_lower_link *link, const nsl_msg *q, uint32_t ms) {
    if (!nsl_begin(&link->client, q, ms, link->tx))
        return false;
    link->waiting_tx = true;
    return true;
}

mc02_result mc02_lower_poll(mc02_lower_link *link, uint32_t ms, nsl_msg *reply) {
    if (nsl_timeout(&link->client, ms)) {
        link->waiting_tx = false;
        return NSL_TIMED_OUT;
    }
    if (link->waiting_tx) {
        if (mc02_link_send(link->tx))
            link->waiting_tx = false;
        return NSL_PENDING;
    }
    for (unsigned i = 0; i < NSL_SIZE; i++) {
        uint8_t byte;
        int rc = mc02_link_read(&byte);
        if (rc < 0)
            link->client.parser.used = 0;
        if (rc <= 0)
            break;
        if (nsl_receive(&link->client, byte, ms, reply))
            return NSL_RECEIVED;
    }
    return NSL_PENDING;
}
