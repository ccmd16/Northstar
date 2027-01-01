#include "northstar/ns_hi91.h"

#include <float.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
               FLT_MAX_EXP == 128, "HI91 requires binary32");

enum {
    MAX_AGE_MS = 50,
    DAY_MS = 86400000,
    BAD_ATTITUDE = 0x00e8 /* WB_CONV, ACC_SAT, GYR_SAT, ATT_CONV */
};

static uint16_t u16le(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t u32le(const uint8_t *p)
{
    return u16le(p) | ((uint32_t)u16le(p + 2) << 16);
}

static bool read_axis(const uint8_t *p, float limit, float *value)
{
    uint32_t bits = u32le(p);
    if ((bits & 0x7f800000u) == 0x7f800000u) return false;
    memcpy(value, &bits, sizeof(bits));
    return *value >= -limit && *value <= limit;
}

static void invalidate(ns_hi91_t *s)
{
    s->progressing = false;
    s->have_time = false;
    s->used = 0;
    s->crc = 0;
}

void ns_hi91_gap(ns_hi91_t *s)
{
    invalidate(s);
    ++s->rejected;
}

bool ns_hi91_fresh(const ns_hi91_t *s, uint32_t now_ms)
{
    return s->progressing && !(s->status & BAD_ATTITUDE) &&
           (now_ms - s->rx_ms) <= MAX_AGE_MS;
}

bool ns_hi91_fresh_hi14r(const ns_hi91_t *s, uint32_t now_ms)
{
    int32_t age_ms;
    if (s == NULL || s->frames == 0UL || !s->progressing) return false;
    /* Guard 1-2ms SysTick race when USART10 IRQ stamps rx_ms after PendSV reads now_ms */
    age_ms = (int32_t)(now_ms - s->rx_ms);
    return age_ms >= -5L && age_ms <= (int32_t)MAX_AGE_MS;
}

static void decode(ns_hi91_t *s, uint32_t now_ms)
{
    const uint8_t *p = s->raw + 6;
    if (p[0] != 0x91) {
        ns_hi91_gap(s);
        return;
    }
    float accel[3], gyro[3], rpy[3];
    for (unsigned i = 0; i < 3; ++i) {
        if (!read_axis(p + 12 + 4*i, 64.0f, &accel[i]) ||
            !read_axis(p + 24 + 4*i, 4096.0f, &gyro[i]) ||
            !read_axis(p + 48 + 4*i, i == 1 ? 90.1f : 180.1f, &rpy[i])) {
            ns_hi91_gap(s);
            return;
        }
    }

    uint32_t t = u32le(p + 8);
    uint32_t dt = t - s->sensor_ms;
    if (s->sensor_ms < DAY_MS && t < s->sensor_ms) dt += DAY_MS;
    s->progressing = s->have_time && dt > 0 && dt <= MAX_AGE_MS &&
                     (now_ms - s->rx_ms) <= MAX_AGE_MS;
    if (s->have_time && !s->progressing) ++s->rejected;
    s->have_time = true;
    s->sensor_ms = t;
    s->rx_ms = now_ms;
    s->status = u16le(p + 1);
    memcpy(s->accel_g, accel, sizeof(accel));
    memcpy(s->gyro_dps, gyro, sizeof(gyro));
    memcpy(s->rpy_deg, rpy, sizeof(rpy));
    ++s->frames;
}

static void append(ns_hi91_t *s, uint8_t byte)
{
    static const uint8_t header[] = {0x5a, 0xa5, 0x4c, 0x00};
    unsigned n = s->used;
    if (n < sizeof(header) && byte != header[n]) {
        if (n >= 2) ns_hi91_gap(s);
        s->used = 0;
        s->crc = 0;
        if (byte != header[0]) return;
        n = 0;
    }
    s->raw[s->used++] = byte;
    if (n == 4 || n == 5) return;
    uint16_t crc = s->crc ^ ((uint16_t)byte << 8);
    for (unsigned i = 0; i < 8; ++i) {
        crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    s->crc = crc;
}

void ns_hi91_feed(ns_hi91_t *s, uint8_t byte, uint32_t now_ms)
{
    append(s, byte);
    if (s->used != sizeof(s->raw)) return;
    if (s->crc != u16le(s->raw + 4)) {
        ++s->crc_errors;
        /* Resync stream without killing progressing flag (real stalls trip MAX_AGE_MS) */
        s->used = 0;
        s->crc = 0;
        for (unsigned i = 1; i < sizeof(s->raw); ++i) append(s, s->raw[i]);
        return;
    }
    s->used = 0;
    s->crc = 0;
    decode(s, now_ms);
}
