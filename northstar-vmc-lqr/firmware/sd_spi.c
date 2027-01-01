#include "sd_spi.h"
#include "mc02_sd_spi3.h"

#include <stddef.h>
#include <stdint.h>

/*
 * Bare-metal SD-over-SPI driver adapted from ARBATOS shared/components/devices/SdSpi.c.
 * Single-owner access from main() thread (preemptible by 500 Hz PendSV control).
 */

#define SD_SPI_SECTOR_SIZE              512U
#define SD_SPI_SELECT_READY_TIMEOUT_MS  500U
#define SD_SPI_WRITE_READY_TIMEOUT_MS   2000U
#define SD_SPI_TRANSFER_TIMEOUT_MS      500U
#define SD_SPI_ENABLE_MULTI_BLOCK_WRITE 1U

#define SD_SPI_CMD0   (0U)
#define SD_SPI_CMD1   (1U)
#define SD_SPI_CMD8   (8U)
#define SD_SPI_CMD9   (9U)
#define SD_SPI_CMD12  (12U)
#define SD_SPI_CMD16  (16U)
#define SD_SPI_CMD17  (17U)
#define SD_SPI_CMD24  (24U)
#define SD_SPI_CMD25  (25U)
#define SD_SPI_CMD55  (55U)
#define SD_SPI_CMD58  (58U)
#define SD_SPI_ACMD41 (41U)

#define SD_SPI_TOKEN_START_BLOCK       0xFEU
#define SD_SPI_TOKEN_MULTI_WRITE_BLOCK 0xFCU
#define SD_SPI_TOKEN_STOP_TRAN         0xFDU

#define SD_SPI_TYPE_MMC  0x01U
#define SD_SPI_TYPE_SDSC 0x02U
#define SD_SPI_TYPE_SDHC 0x04U

static uint8_t SdSpiInited = 0U;
static uint8_t SdSpiType = 0U;
static int     SdSpiErr = 0;

static void SdSpiTxDummy(uint32_t count) {
    while (count-- > 0UL) {
        (void)SdSpiPortTxrx(0xFFU);
    }
}

static uint8_t SdSpiWaitReady(uint32_t timeout_ms) {
    uint32_t start = SdSpiPortTickMs();
    do {
        if (SdSpiPortTxrx(0xFFU) == 0xFFU) {
            return 1U;
        }
    } while ((uint32_t)(SdSpiPortTickMs() - start) < timeout_ms);
    return 0U;
}

static void SdSpiDeselect(void) {
    SdSpiPortCsHigh();
    (void)SdSpiPortTxrx(0xFFU);
}

static uint8_t SdSpiSelect(void) {
    SdSpiPortCsLow();
    (void)SdSpiPortTxrx(0xFFU);
    if (SdSpiWaitReady(SD_SPI_SELECT_READY_TIMEOUT_MS) == 0U) {
        SdSpiDeselect();
        return 0U;
    }
    return 1U;
}

static uint8_t SdSpiSendCmd(uint8_t cmd, uint32_t arg) {
    uint8_t buf[6];
    uint8_t crc = 0x01U;
    uint8_t i;

    if (cmd == SD_SPI_CMD0) {
        crc = 0x95U;
    } else if (cmd == SD_SPI_CMD8) {
        crc = 0x87U;
    }

    buf[0] = (uint8_t)(0x40U | cmd);
    buf[1] = (uint8_t)(arg >> 24U);
    buf[2] = (uint8_t)(arg >> 16U);
    buf[3] = (uint8_t)(arg >> 8U);
    buf[4] = (uint8_t)(arg);
    buf[5] = crc;

    if (cmd == SD_SPI_CMD12) {
        (void)SdSpiPortTxrx(0xFFU);
    }

    for (i = 0U; i < sizeof(buf); ++i) {
        (void)SdSpiPortTxrx(buf[i]);
    }

    for (i = 0U; i < 10U; ++i) {
        uint8_t r = SdSpiPortTxrx(0xFFU);
        if ((r & 0x80U) == 0U) {
            return r;
        }
    }
    return 0xFFU;
}

static uint8_t SdSpiSendAcmd(uint8_t acmd, uint32_t arg) {
    uint8_t r = SdSpiSendCmd(SD_SPI_CMD55, 0UL);
    if (r > 1U) {
        return r;
    }
    return SdSpiSendCmd(acmd, arg);
}

static int SdSpiRecvData(uint8_t *buf, uint32_t len, uint32_t timeout_ms) {
    uint32_t start = SdSpiPortTickMs();
    uint8_t token = 0xFFU;
    do {
        token = SdSpiPortTxrx(0xFFU);
        if (token == SD_SPI_TOKEN_START_BLOCK) {
            break;
        }
    } while ((uint32_t)(SdSpiPortTickMs() - start) < timeout_ms);

    if (token != SD_SPI_TOKEN_START_BLOCK) {
        return -1;
    }

    if (SdSpiPortReceive(buf, (uint16_t)len, timeout_ms) != 0) {
        return -2;
    }
    (void)SdSpiPortTxrx(0xFFU);
    (void)SdSpiPortTxrx(0xFFU);
    return 0;
}

static int SdSpiXmitDataToken(const uint8_t *buf, uint32_t len, uint8_t token) {
    uint8_t resp;
    if (SdSpiWaitReady(SD_SPI_WRITE_READY_TIMEOUT_MS) == 0U) {
        return -1;
    }

    (void)SdSpiPortTxrx(token);
    if (SdSpiPortTransmit(buf, (uint16_t)len, SD_SPI_TRANSFER_TIMEOUT_MS) != 0) {
        return -2;
    }

    (void)SdSpiPortTxrx(0xFFU);
    (void)SdSpiPortTxrx(0xFFU);

    resp = SdSpiPortTxrx(0xFFU);
    if ((resp & 0x1FU) != 0x05U) {
        return -3;
    }

    if (SdSpiWaitReady(SD_SPI_WRITE_READY_TIMEOUT_MS) == 0U) {
        return -4;
    }
    return 0;
}

int SdSpiInit(void) {
    uint8_t r = 0xFFU;
    uint8_t ocr[4] = {0};
    uint8_t n;

    SdSpiInited = 0U;
    SdSpiType = 0U;
    SdSpiErr = 0;

    SdSpiPortSetSpeed(SD_SPI_PORT_SPEED_INIT);
    SdSpiPortCsHigh();
    /* Flush any interrupted transaction across warm MCU reset with >= 256 clocks */
    SdSpiTxDummy(32UL);

    for (n = 0U; n < 20U; ++n) {
        if (SdSpiSelect() != 0U) {
            r = SdSpiSendCmd(SD_SPI_CMD0, 0UL);
            SdSpiDeselect();
            if (r == 0x01U) {
                break;
            }
        }
        /* Attempt STOP_TRANSMISSION in case card was interrupted mid-block before reset */
        if (n == 4U && SdSpiSelect() != 0U) {
            (void)SdSpiSendCmd(SD_SPI_CMD12, 0UL);
            SdSpiDeselect();
        }
        SdSpiPortDelayMs(2UL);
    }
    if (r != 0x01U) {
        SdSpiErr = -1;
        return -1;
    }

    if (SdSpiSelect() == 0U) {
        SdSpiErr = -2;
        return -2;
    }
    r = SdSpiSendCmd(SD_SPI_CMD8, 0x000001AAUL);
    if (r == 0x01U) {
        uint8_t i;
        uint32_t start;
        for (i = 0U; i < 4U; ++i) {
            ocr[i] = SdSpiPortTxrx(0xFFU);
        }
        SdSpiDeselect();

        if (ocr[2] != 0x01U || ocr[3] != 0xAAU) {
            SdSpiErr = -3;
            return -3;
        }

        start = SdSpiPortTickMs();
        do {
            if (SdSpiSelect() == 0U) {
                SdSpiErr = -4;
                return -4;
            }
            r = SdSpiSendAcmd(SD_SPI_ACMD41, 0x40000000UL);
            SdSpiDeselect();
            if (r == 0U) {
                break;
            }
            SdSpiPortDelayMs(2UL);
        } while ((uint32_t)(SdSpiPortTickMs() - start) < 1500UL);

        if (r != 0U) {
            SdSpiErr = -5;
            return -5;
        }

        if (SdSpiSelect() == 0U) {
            SdSpiErr = -6;
            return -6;
        }
        r = SdSpiSendCmd(SD_SPI_CMD58, 0UL);
        if (r != 0U) {
            SdSpiDeselect();
            SdSpiErr = -7;
            return -7;
        }
        for (i = 0U; i < 4U; ++i) {
            ocr[i] = SdSpiPortTxrx(0xFFU);
        }
        SdSpiDeselect();

        SdSpiType = ((ocr[0] & 0x40U) != 0U) ? SD_SPI_TYPE_SDHC : SD_SPI_TYPE_SDSC;
    } else {
        uint8_t cmd = SD_SPI_ACMD41;
        uint8_t type = SD_SPI_TYPE_SDSC;
        uint32_t start;
        SdSpiDeselect();

        start = SdSpiPortTickMs();
        do {
            if (SdSpiSelect() == 0U) {
                SdSpiErr = -8;
                return -8;
            }
            r = SdSpiSendAcmd(cmd, 0UL);
            SdSpiDeselect();
            if (r <= 1U) {
                break;
            }
            SdSpiPortDelayMs(2UL);
        } while ((uint32_t)(SdSpiPortTickMs() - start) < 1500UL);

        if (r > 1U) {
            cmd = SD_SPI_CMD1;
            type = SD_SPI_TYPE_MMC;
            start = SdSpiPortTickMs();
            do {
                if (SdSpiSelect() == 0U) {
                    SdSpiErr = -9;
                    return -9;
                }
                r = SdSpiSendCmd(cmd, 0UL);
                SdSpiDeselect();
                if (r == 0U) {
                    break;
                }
                SdSpiPortDelayMs(2UL);
            } while ((uint32_t)(SdSpiPortTickMs() - start) < 1500UL);
        }

        if (r != 0U) {
            SdSpiErr = -10;
            return -10;
        }

        if (SdSpiSelect() == 0U) {
            SdSpiErr = -11;
            return -11;
        }
        r = SdSpiSendCmd(SD_SPI_CMD16, SD_SPI_SECTOR_SIZE);
        SdSpiDeselect();
        if (r != 0U) {
            SdSpiErr = -12;
            return -12;
        }
        SdSpiType = type;
    }

    SdSpiPortSetSpeed(SD_SPI_PORT_SPEED_FAST);
    SdSpiInited = 1U;
    SdSpiErr = 0;
    return 0;
}

int SdSpiLastErr(void) {
    return SdSpiErr;
}

int SdSpiIsReady(void) {
    return (SdSpiInited != 0U) ? 1 : 0;
}

SdSpiCardType SdSpiGetCardType(void) {
    if (SdSpiInited == 0U) {
        return SD_SPI_CARD_NONE;
    }
    if ((SdSpiType & SD_SPI_TYPE_SDHC) != 0U) {
        return SD_SPI_CARD_SDHC;
    }
    if ((SdSpiType & SD_SPI_TYPE_SDSC) != 0U) {
        return SD_SPI_CARD_SDSC;
    }
    if ((SdSpiType & SD_SPI_TYPE_MMC) != 0U) {
        return SD_SPI_CARD_MMC;
    }
    return SD_SPI_CARD_NONE;
}

int SdSpiSync(void) {
    uint8_t ready;
    if (SdSpiInited == 0U) {
        return -1;
    }
    if (SdSpiSelect() == 0U) {
        return -2;
    }
    ready = SdSpiWaitReady(SD_SPI_WRITE_READY_TIMEOUT_MS);
    SdSpiDeselect();
    return (ready != 0U) ? 0 : -3;
}

int SdSpiRead(uint8_t *buf, uint32_t sector, uint32_t count) {
    uint32_t addr;
    uint32_t i;

    if (SdSpiInited == 0U || buf == NULL || count == 0UL) {
        return -1;
    }

    addr = sector;
    if ((SdSpiType & SD_SPI_TYPE_SDHC) == 0U) {
        addr *= SD_SPI_SECTOR_SIZE;
    }

    for (i = 0UL; i < count; ++i) {
        uint8_t r;
        if (SdSpiSelect() == 0U) {
            return -2;
        }
        r = SdSpiSendCmd(SD_SPI_CMD17, addr);
        if (r != 0U) {
            SdSpiDeselect();
            return -3;
        }
        if (SdSpiRecvData(buf, SD_SPI_SECTOR_SIZE, 200UL) != 0) {
            SdSpiDeselect();
            return -4;
        }
        SdSpiDeselect();
        buf += SD_SPI_SECTOR_SIZE;
        addr += ((SdSpiType & SD_SPI_TYPE_SDHC) != 0U) ? 1UL : SD_SPI_SECTOR_SIZE;
    }
    return 0;
}

int SdSpiWrite(const uint8_t *buf, uint32_t sector, uint32_t count) {
    uint32_t addr;
    uint32_t i;
    uint32_t attempt;
    int last_err = -1;

    if (SdSpiInited == 0U || buf == NULL || count == 0UL) {
        return -1;
    }

    addr = sector;
    if ((SdSpiType & SD_SPI_TYPE_SDHC) == 0U) {
        addr *= SD_SPI_SECTOR_SIZE;
    }

#if SD_SPI_ENABLE_MULTI_BLOCK_WRITE
    if (count > 1UL) {
        for (attempt = 0UL; attempt < 2UL; ++attempt) {
            uint8_t r;
            const uint8_t *p = buf;
            if (attempt > 0UL) {
                (void)SdSpiSelect();
                (void)SdSpiSendCmd(SD_SPI_CMD12, 0UL);
                SdSpiDeselect();
            }
            if (SdSpiSelect() == 0U) {
                last_err = -2;
                continue;
            }
            r = SdSpiSendCmd(SD_SPI_CMD25, addr);
            if (r != 0U) {
                SdSpiDeselect();
                last_err = -3;
                continue;
            }
            last_err = 0;
            for (i = 0UL; i < count; ++i) {
                if (SdSpiXmitDataToken(p, SD_SPI_SECTOR_SIZE, SD_SPI_TOKEN_MULTI_WRITE_BLOCK) != 0) {
                    (void)SdSpiPortTxrx(SD_SPI_TOKEN_STOP_TRAN);
                    SdSpiDeselect();
                    last_err = -4;
                    break;
                }
                p += SD_SPI_SECTOR_SIZE;
            }
            if (last_err != 0) {
                continue;
            }
            (void)SdSpiPortTxrx(SD_SPI_TOKEN_STOP_TRAN);
            if (SdSpiWaitReady(SD_SPI_WRITE_READY_TIMEOUT_MS) == 0U) {
                SdSpiDeselect();
                last_err = -5;
                continue;
            }
            SdSpiDeselect();
            return 0;
        }
        /* Fall back to single-block CMD24 writes if CMD25 failed on transient SPI glitch */
    }
#endif

    for (i = 0UL; i < count; ++i) {
        last_err = -1;
        for (attempt = 0UL; attempt < 3UL; ++attempt) {
            uint8_t r;
            if (attempt > 0UL) {
                (void)SdSpiSelect();
                (void)SdSpiSendCmd(SD_SPI_CMD12, 0UL);
                SdSpiDeselect();
            }
            if (SdSpiSelect() == 0U) {
                last_err = -2;
                continue;
            }
            r = SdSpiSendCmd(SD_SPI_CMD24, addr);
            if (r != 0U) {
                SdSpiDeselect();
                last_err = -3;
                continue;
            }
            if (SdSpiXmitDataToken(buf, SD_SPI_SECTOR_SIZE, SD_SPI_TOKEN_START_BLOCK) != 0) {
                SdSpiDeselect();
                last_err = -4;
                continue;
            }
            SdSpiDeselect();
            last_err = 0;
            break;
        }
        if (last_err != 0) {
            return last_err;
        }
        buf += SD_SPI_SECTOR_SIZE;
        addr += ((SdSpiType & SD_SPI_TYPE_SDHC) != 0U) ? 1UL : SD_SPI_SECTOR_SIZE;
    }
    return 0;
}

int SdSpiGetSectorCount(uint32_t *out_sectors) {
    uint8_t csd[16];
    uint8_t r;
    uint32_t sectors = 0UL;

    if (SdSpiInited == 0U || out_sectors == NULL) {
        return -1;
    }
    if (SdSpiSelect() == 0U) {
        return -2;
    }
    r = SdSpiSendCmd(SD_SPI_CMD9, 0UL);
    if (r != 0U) {
        SdSpiDeselect();
        return -3;
    }
    if (SdSpiRecvData(csd, 16UL, 200UL) != 0) {
        SdSpiDeselect();
        return -4;
    }
    SdSpiDeselect();

    if ((csd[0] & 0xC0U) == 0x40U) {
        uint32_t c_size = ((uint32_t)(csd[7] & 0x3FU) << 16U) |
                          ((uint32_t)csd[8] << 8U) |
                          (uint32_t)csd[9];
        sectors = (c_size + 1UL) * 1024UL;
    } else {
        uint32_t read_bl_len = (uint32_t)(csd[5] & 0x0FU);
        uint32_t c_size = ((uint32_t)(csd[6] & 0x03U) << 10U) |
                          ((uint32_t)csd[7] << 2U) |
                          ((uint32_t)(csd[8] & 0xC0U) >> 6U);
        uint32_t c_size_mult = ((uint32_t)(csd[9] & 0x03U) << 1U) |
                               ((uint32_t)(csd[10] & 0x80U) >> 7U);
        uint32_t block_len = 1UL << read_bl_len;
        uint32_t mult = 1UL << (c_size_mult + 2U);
        uint32_t blocknr = (c_size + 1UL) * mult;
        uint32_t capacity = blocknr * block_len;
        sectors = capacity / SD_SPI_SECTOR_SIZE;
    }

    *out_sectors = sectors;
    return (sectors != 0UL) ? 0 : -5;
}
