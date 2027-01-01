#include "mc02_tf_card.h"
#include "mc02_sd_spi3.h"
#include "sd_spi.h"
#include "fatfs/ff.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 走固件实际文件系统和写卡流程，所有扇区都在内存里。 */
#define SECTORS 8192U
static uint8_t disk[SECTORS * 512U];
static ns_tf_ring_t ring;
static unsigned syncs;
static bool failSync;
static const ns_tf_time_t rtc = {27, 1, 1, 13, 5, 26, 1};

DWORD get_fattime(void) { return TfFatTime(&rtc); }
int SdSpiInit(void) { return 0; }
int SdSpiLastErr(void) { return 0; }
int SdSpiGetSectorCount(uint32_t *n) { *n = SECTORS; return 0; }
int SdSpiSync(void) { ++syncs; return failSync ? -1 : 0; }
SdSpiCardType SdSpiGetCardType(void) { return SD_SPI_CARD_SDHC; }
void SdSpiPortDelayMs(uint32_t ms) { (void)ms; }

int SdSpiRead(uint8_t *buf, uint32_t sector, uint32_t n)
{
    assert(sector < SECTORS && n <= SECTORS - sector);
    memcpy(buf, &disk[sector * 512U], n * 512U);
    return 0;
}

int SdSpiWrite(const uint8_t *buf, uint32_t sector, uint32_t n)
{
    assert(sector < SECTORS && n <= SECTORS - sector);
    memcpy(&disk[sector * 512U], buf, n * 512U);
    return 0;
}

static void fakeFat16(void)
{
    disk[0] = 0xEB;
    disk[12] = 2; /* 512 字节扇区 */
    disk[13] = disk[14] = disk[16] = 1;
    disk[17] = 64;
    disk[20] = 32;
    disk[21] = 0xF8;
    disk[22] = 32;
    memcpy(disk + 54, "FAT16   ", 8);
    disk[510] = 0x55;
    disk[511] = 0xAA;
    memcpy(disk + 512, "\xf8\xff\xff\xff", 4);
    memcpy(disk + 33 * 512, "IMU0011 CSV", 11);
}

int main(void)
{
    static char data[131072];
    char header[NS_TF_CSV_CAP], row[NS_TF_CSV_CAP];
    ns_tf_sample_t sample = {.rtc = rtc, .mode = 3U};
    FIL file;
    FILINFO info;
    UINT size;
    fakeFat16();
    ns_tf_ring_init(&ring);
    mc02_tf_init(NULL);
    mc02_tf_service(10, 3, &ring, 0);
    assert(mc02_tf_is_mounted());
    unsigned before = syncs;
    for (unsigned i = 0; i < 200; ++i) {
        sample.t_ms = 20U + 10U * i;
        sample.stop_event = i == 199U;
        assert(ns_tf_ring_push(&ring, &sample));
    }
    /* 模拟前台滞后，停机行排到最后，早于定时同步也必须写完。 */
    for (unsigned i = 0; i < 200 && ns_tf_ring_used(&ring); ++i) {
        mc02_tf_service(50U + i, 3, &ring, 0);
    }
    assert(!ns_tf_ring_used(&ring) && syncs > before);
    assert(f_stat("0:/IMU0011.CSV", &info) == FR_OK && info.fsize == 0);
    assert(f_stat("0:/IMU0012.CSV", &info) == FR_OK);
    assert((((DWORD)info.fdate << 16) | info.ftime) == get_fattime());
    assert(f_open(&file, "0:/IMU0012.CSV", FA_READ) == FR_OK);
    assert(f_read(&file, data, sizeof(data), &size) == FR_OK && size < sizeof(data));
    assert(f_close(&file) == FR_OK);
    size_t pos = ns_tf_format_csv_header(header, sizeof(header));
    assert(pos && !memcmp(data, header, pos));
    for (unsigned i = 0; i < 200; ++i) {
        sample.t_ms = 20U + 10U * i;
        sample.stop_event = i == 199U;
        size_t n = ns_tf_format_csv_row(&sample, row, sizeof(row));
        assert(n && pos + n <= size && !memcmp(data + pos, row, n));
        pos += n;
    }
    assert(pos == size);
    failSync = true;
    assert(ns_tf_ring_push(&ring, &sample));
    mc02_tf_service(300, 0, &ring, 0);
    assert(!mc02_tf_is_mounted() && ns_tf_ring_used(&ring) == 1);
    failSync = false;
    mc02_tf_service(2500, 0, &ring, 0);
    assert(mc02_tf_is_mounted() && !ns_tf_ring_used(&ring));
    assert(f_stat("0:/IMU0013.CSV", &info) == FR_OK && info.fsize > strlen(header));
    printf("PASS: FAT16, old file retained, timestamp, 200 rows (%u bytes), stop sync, retry.\n", size);
    return 0;
}
