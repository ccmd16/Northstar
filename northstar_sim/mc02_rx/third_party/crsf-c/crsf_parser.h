#ifndef CRSF_PARSER_H
#define CRSF_PARSER_H

#include <stdint.h>
#include <string.h>
#include "crsf.h"

typedef void (*crsf_frame_handler_t)(uint8_t type,
                                     uint8_t dest_addr, // 0 for non-extended frames
                                     uint8_t orig_addr, // 0 for non-extended frames
                                     const uint8_t *payload,
                                     uint8_t payload_len);

typedef struct
{
    uint8_t buffer[CRSF_FRAME_SIZE_MAX];
    uint8_t buffer_len;
    uint8_t address;
    crsf_frame_handler_t handler;
} crsf_parser_t;

static inline void crsf_parser_init(crsf_parser_t *p,
                                    uint8_t address,
                                    crsf_frame_handler_t handler)
{
    p->buffer_len = 0;
    p->address = address;
    p->handler = handler;
}

static inline void crsf_parser_feed(crsf_parser_t *p,
                                    const uint8_t *data,
                                    uint16_t data_len)
{
    uint16_t idx = 0;
    while (idx < data_len)
    {
        uint8_t b = data[idx++];

        if (p->buffer_len == 0)
        {
            if (b != p->address)
            {
                continue;
            }
        }

        if (p->buffer_len < sizeof(p->buffer))
        {
            p->buffer[p->buffer_len++] = b;
        }
        else
        {
            p->buffer_len = 0;
            continue;
        }

        if (p->buffer_len < 2)
        {
            continue;
        }

        uint8_t length_field = p->buffer[1];
        if (length_field < 2 ||
            length_field > (sizeof(p->buffer) - 2))
        {
            memmove(p->buffer,
                    p->buffer + 1,
                    --p->buffer_len);
            continue;
        }

        uint16_t frame_size = (uint16_t)length_field + 2;
        if (p->buffer_len < frame_size)
        {
            continue;
        }

        uint8_t crc_expected = crsf_crc8(&p->buffer[2],
                                         (uint8_t)(length_field - 1));
        uint8_t crc_received = p->buffer[frame_size - 1];

        if (crc_expected == crc_received &&
            p->handler)
        {
            uint8_t type = p->buffer[2];
            uint8_t payload_len = (uint8_t)(length_field - 2);
            const uint8_t *payload = &p->buffer[3];

            uint8_t dest = 0;
            uint8_t orig = 0;

            if (CRSF_TYPE_IS_EXTENDED(type))
            {
                if (payload_len >= 2)
                {
                    dest = payload[0];
                    orig = payload[1];
                    payload += 2;
                    payload_len = (uint8_t)(payload_len - 2);
                    p->handler(type,
                               dest, orig,
                               payload, payload_len);
                } // else malformed extended frame, drop silently
            }
            else
            {
                p->handler(type,
                           dest, orig,
                           payload, payload_len);
            }
        }

        uint8_t remaining = (uint8_t)(p->buffer_len - frame_size);
        if (remaining)
        {
            memmove(p->buffer,
                    p->buffer + frame_size,
                    remaining);
        }
        p->buffer_len = remaining;
    }
}

#endif // CRSF_PARSER_H
