#include "northstar/ns_hi91.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "HI91 failed at line %d: %s\n", __LINE__, #x); exit(1); \
} } while (0)

/* HiPNUC, serial protocol section 2.2.1, December 2026 test vector. */
static const uint8_t reference[82] = {
    0x5A, 0xA5, 0x4C, 0x00, 0x18, 0x4A, 0x91, 0x08, 0x14, 0x23,
    0x09, 0xA2, 0xC4, 0x47, 0x08, 0x15, 0x1C, 0x00, 0xCC, 0xE8,
    0x61, 0xBE, 0x9A, 0x35, 0x56, 0x3E, 0x65, 0xEA, 0x72, 0x3F,
    0x31, 0xD0, 0x7C, 0xBD, 0x75, 0xDD, 0xC5, 0xBB, 0x6B, 0xD7,
    0x24, 0xBC, 0x89, 0x88, 0xFC, 0x40, 0x01, 0x00, 0x6A, 0x41,
    0xAB, 0x2A, 0x70, 0xC2, 0x96, 0xD4, 0x50, 0x41, 0xED, 0x03,
    0x43, 0x41, 0x41, 0xF4, 0xF4, 0xC2, 0xCC, 0xCA, 0xF8, 0xBE,
    0x73, 0x6A, 0x19, 0xBE, 0xF0, 0x00, 0x1C, 0x3D, 0x8D, 0x37,
    0x5C, 0x3F
};

static void put_u32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(x >> (8*i));
}

static void checksum(uint8_t *f)
{
    uint16_t crc = 0;
    for (unsigned i = 0; i < sizeof(reference); ++i) {
        if (i == 4 || i == 5) continue;
        /* Bytewise algebraic form, independent of the production bit loop. */
        uint8_t x = (uint8_t)((crc >> 8) ^ f[i]);
        x ^= x >> 4;
        crc = (uint16_t)((crc << 8) ^ (x << 12) ^ (x << 5) ^ x);
    }
    f[4] = (uint8_t)crc;
    f[5] = (uint8_t)(crc >> 8);
}

static void send_bytes(ns_hi91_t *s, const uint8_t *f, unsigned n, uint32_t now)
{
    for (unsigned i = 0; i < n; ++i) ns_hi91_feed(s, f[i], now);
}

static void sample(ns_hi91_t *s, uint32_t t, uint32_t now, uint16_t status)
{
    uint8_t f[82];
    memcpy(f, reference, sizeof(f));
    f[7] = (uint8_t)status;
    f[8] = (uint8_t)(status >> 8);
    put_u32(f + 14, t);
    checksum(f);
    send_bytes(s, f, sizeof(f), now);
}

static void test_reference(void)
{
    ns_hi91_t s = {0};
    CHECK(!ns_hi91_fresh(&s, 0));
    send_bytes(&s, reference, 81, 8);
    CHECK(!s.frames);
    ns_hi91_feed(&s, reference[81], 9);
    CHECK(s.frames == 1 && s.rx_ms == 9 && s.sensor_ms == 1840392);
    CHECK(s.status == 0x1408 && !ns_hi91_fresh(&s, 9));
    CHECK(s.rpy_deg[0] > 13.05f && s.rpy_deg[0] < 13.06f);
    CHECK(s.rpy_deg[1] > 12.18f && s.rpy_deg[1] < 12.19f);
    CHECK(s.rpy_deg[2] > -122.48f && s.rpy_deg[2] < -122.47f);
    CHECK(s.gyro_dps[0] > -0.062f && s.gyro_dps[0] < -0.061f);
    CHECK(s.accel_g[2] > 0.948f && s.accel_g[2] < 0.950f);

    uint8_t f[82];
    memcpy(f, reference, sizeof(f));
    f[8] = 0x15; /* Older test vector. */
    checksum(f);
    CHECK(f[4] == 0x14 && f[5] == 0xbb);
    send_bytes(&s, f, sizeof(f), 19);
    CHECK(s.frames == 2 && s.crc_errors == 0 && s.status == 0x1508);
}

static void test_time(void)
{
    ns_hi91_t s = {0};
    sample(&s, 86399995, UINT32_MAX - 4, 0);
    CHECK(!ns_hi91_fresh(&s, UINT32_MAX - 4));
    sample(&s, 5, 5, 0x0e04);
    CHECK(ns_hi91_fresh(&s, 5) && ns_hi91_fresh(&s, 35));
    CHECK(!ns_hi91_fresh(&s, 36));
    sample(&s, 5, 15, 0);
    CHECK(!ns_hi91_fresh(&s, 15) && s.rejected == 1);
    sample(&s, 15, 25, 0);
    CHECK(ns_hi91_fresh(&s, 25));
    sample(&s, 1, 35, 0);
    CHECK(!ns_hi91_fresh(&s, 35));
    sample(&s, 11, 45, 0);
    CHECK(ns_hi91_fresh(&s, 45));
    sample(&s, 51, 55, 0);
    CHECK(!ns_hi91_fresh(&s, 55));
    sample(&s, 61, 100, 0);
    CHECK(!ns_hi91_fresh(&s, 100));
    sample(&s, UINT32_MAX - 9, 110, 0);
    CHECK(!ns_hi91_fresh(&s, 110));
    sample(&s, 0, 120, 0);
    CHECK(ns_hi91_fresh(&s, 120));
    const uint16_t flags[] = {8, 32, 64, 128};
    for (unsigned i = 0; i < 4; ++i) {
        sample(&s, 10 + 10*i, 130 + 10*i, flags[i]);
        CHECK(s.status == flags[i] && !ns_hi91_fresh(&s, 130 + 10*i));
    }
    sample(&s, 50, 170, 0x1e10);
    CHECK(ns_hi91_fresh(&s, 170));
    send_bytes(&s, reference, 31, 171);
    ns_hi91_gap(&s);
    CHECK(!ns_hi91_fresh(&s, 171) && s.rx_ms == 170 && !s.used);
    sample(&s, 60, 180, 0);
    CHECK(!ns_hi91_fresh(&s, 180));
    sample(&s, 70, 190, 0);
    CHECK(ns_hi91_fresh(&s, 190));
}

static void test_corruption(void)
{
    for (unsigned n = 1; n < sizeof(reference); ++n) {
        ns_hi91_t s = {0};
        send_bytes(&s, reference, n, 10);
        send_bytes(&s, reference, sizeof(reference), 20);
        CHECK(s.frames == 1 && s.rx_ms == 20);
    }
    ns_hi91_t s = {0};
    uint8_t f[82];
    memcpy(f, reference, sizeof(f));
    f[2] = 0xff;
    send_bytes(&s, f, sizeof(f), 0);
    CHECK(s.rejected == 1 && s.frames == 0);
    f[2] = 76;
    f[6] = 0x83;
    checksum(f);
    send_bytes(&s, f, sizeof(f), 1);
    CHECK(s.rejected == 2 && s.frames == 0);
    sample(&s, 100, 10, 0);
    sample(&s, 110, 20, 0);
    CHECK(ns_hi91_fresh(&s, 20));
    f[6] = 0x91; /* Stale CRC. */
    send_bytes(&s, f, sizeof(f), 21);
    CHECK(!ns_hi91_fresh(&s, 21) && s.frames == 2 && s.crc_errors == 1);
    const unsigned offset[] = {12, 28, 56, 52};
    const uint32_t invalid[] = {0x7fc00000, 0xff800000, 0x7f7fffff, 0x42c80000};
    for (unsigned i = 0; i < 4; ++i) {
        memcpy(f, reference, sizeof(f));
        put_u32(f + 6 + offset[i], invalid[i]);
        checksum(f);
        send_bytes(&s, f, sizeof(f), 22 + i);
        CHECK(s.frames == 2 && s.rx_ms == 20 && s.rejected == 3 + i);
    }
    memcpy(f, reference, sizeof(f));
    put_u32(f + 6 + 4, 0x7fc00000);  /* Optional pressure. */
    put_u32(f + 6 + 36, 0x7fc00000); /* Optional magnetometer. */
    checksum(f);
    send_bytes(&s, f, sizeof(f), 30);
    CHECK(s.frames == 3 && s.rx_ms == 30);
}

int main(void)
{
    test_reference();
    test_time();
    test_corruption();
    puts("HI91 parser tests passed");
    return 0;
}
