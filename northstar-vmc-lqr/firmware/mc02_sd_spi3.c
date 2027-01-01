#include "mc02_sd_spi3.h"
#include "stm32h723_mc02_regs.h"

#include <stdbool.h>
#include <stddef.h>

/*
 * Bare-metal TF/SD SPI3 driver for DM-MC02-H7 (verified from ARBATOS DmMc02H7
 * BspSdSpiPort.c and mc02-h7-schematic.pdf Extension IO P16):
 *   SPI3_SCK  = PC10 (AF6)
 *   SPI3_MISO = PC11 (AF6, Pull-Up)
 *   SPI3_MOSI = PC12 (AF6)
 *   SD_CS     = PE14 (GPIO Output Push-Pull, active low)
 *
 * Kernel clock: SPI123SEL = per_ck (64 MHz HSI).
 *   Init speed: MBR=/256 -> 250 kHz (<= 400 kHz)
 *   Fast speed: MBR=/8   -> 8.0 MHz (matches ARBATOS SD_SPI_PORT_FAST_MAX_HZ)
 */

#define GPIOE_REGS           ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define RCC_APB1LENR_REG     NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_SPI3EN  (1UL << 15)
#define RCC_AHB4ENR_GPIOEEN  (1UL << 4)

#define SPI3_BASE_ADDR       0x40003C00UL
#define SPI3_CR1_REG         NS_REG32(SPI3_BASE_ADDR + 0x00UL)
#define SPI3_CR2_REG         NS_REG32(SPI3_BASE_ADDR + 0x04UL)
#define SPI3_CFG1_REG        NS_REG32(SPI3_BASE_ADDR + 0x08UL)
#define SPI3_CFG2_REG        NS_REG32(SPI3_BASE_ADDR + 0x0CUL)
#define SPI3_SR_REG          NS_REG32(SPI3_BASE_ADDR + 0x14UL)
#define SPI3_IFCR_REG        NS_REG32(SPI3_BASE_ADDR + 0x18UL)
#define SPI3_TXDR_BYTE       (*(volatile uint8_t *)(uintptr_t)(SPI3_BASE_ADDR + 0x20UL))
#define SPI3_RXDR_BYTE       (*(volatile uint8_t *)(uintptr_t)(SPI3_BASE_ADDR + 0x30UL))

#define SPI_CR1_SPE          (1UL << 0)
#define SPI_CR1_CSTART       (1UL << 9)
#define SPI_CR1_SSI          (1UL << 12)
#define SPI_SR_RXP           (1UL << 0)
#define SPI_SR_TXP           (1UL << 1)
#define SPI_SR_EOT           (1UL << 3)

static bool s_spi3_inited = false;
static uint32_t s_spi3_mbr = 7UL; /* Default /256 -> 250 kHz */

static void sd_spi3_hw_init(uint32_t mbr) {
    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIOEEN);
    /* Ensure per_ck (64 MHz HSI) feeds SPI123 */
    RCC_D2CCIP1R_REG = (RCC_D2CCIP1R_REG & ~(7UL << 12U)) | (4UL << 12U);
    RCC_APB1LENR_REG |= RCC_APB1LENR_SPI3EN;
    (void)RCC_APB1LENR_REG;

    /* PE14 = SD_CS output HIGH */
    GPIOE_REGS->BSRR = (1UL << 14U);
    GPIOE_REGS->OSPEEDR = (GPIOE_REGS->OSPEEDR & ~(3UL << 28U)) | (2UL << 28U);
    GPIOE_REGS->PUPDR = (GPIOE_REGS->PUPDR & ~(3UL << 28U)) | (1UL << 28U);
    GPIOE_REGS->MODER = (GPIOE_REGS->MODER & ~(3UL << 28U)) | (1UL << 28U);

    /* PC10 = SCK (AF6), PC11 = MISO (AF6, Pull-Up), PC12 = MOSI (AF6) */
    GPIOC_REGS->AFRH = (GPIOC_REGS->AFRH & ~((0xFUL << 8U) | (0xFUL << 12U) | (0xFUL << 16U))) |
                       ((6UL << 8U) | (6UL << 12U) | (6UL << 16U));
    GPIOC_REGS->OSPEEDR = (GPIOC_REGS->OSPEEDR & ~((3UL << 20U) | (3UL << 22U) | (3UL << 24U))) |
                          ((2UL << 20U) | (2UL << 22U) | (2UL << 24U));
    GPIOC_REGS->PUPDR = (GPIOC_REGS->PUPDR & ~((3UL << 20U) | (3UL << 22U) | (3UL << 24U))) |
                        (1UL << 22U); /* Pull-up on MISO (PC11) */
    GPIOC_REGS->MODER = (GPIOC_REGS->MODER & ~((3UL << 20U) | (3UL << 22U) | (3UL << 24U))) |
                        ((2UL << 20U) | (2UL << 22U) | (2UL << 24U));

    SPI3_CR1_REG = 0UL;
    SPI3_IFCR_REG = 0x0FF8UL;
    SPI3_CR1_REG = SPI_CR1_SSI;
    SPI3_CFG1_REG = ((mbr & 7UL) << 28U) | 7UL;       /* 8-bit, FTHLV=0 */
    SPI3_CFG2_REG = (1UL << 26U) | (1UL << 22U);      /* SSM=1, MASTER=1, Mode 0 */

    s_spi3_mbr = mbr & 7UL;
    s_spi3_inited = true;
}

static void sd_spi3_ensure_ready(void) {
    if (!s_spi3_inited) {
        sd_spi3_hw_init(7UL); /* 250 kHz init speed */
    }
}

static int sd_spi3_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms) {
    uint16_t tx_done = 0U;
    uint16_t rx_done = 0U;
    uint32_t start_ms;

    if (len == 0U) {
        return 0;
    }

    sd_spi3_ensure_ready();
    start_ms = g_ns_systick_ms;
    if (timeout_ms == 0UL) {
        timeout_ms = 10UL;
    }

    SPI3_IFCR_REG = 0x0FF8UL;
    SPI3_CR2_REG = (uint32_t)len;
    SPI3_CR1_REG = SPI_CR1_SSI | SPI_CR1_SPE;
    SPI3_CR1_REG = SPI_CR1_SSI | SPI_CR1_SPE | SPI_CR1_CSTART;

    while (tx_done < len || rx_done < len) {
        uint32_t sr = SPI3_SR_REG;
        /* Keep <= 8 bytes in-flight so PendSV preemption never overflows the 16-byte RX FIFO */
        if (tx_done < len && (uint16_t)(tx_done - rx_done) < 8U && ((sr & SPI_SR_TXP) != 0UL)) {
            SPI3_TXDR_BYTE = (tx != NULL) ? tx[tx_done] : 0xFFU;
            ++tx_done;
        }
        if (rx_done < len && ((sr & SPI_SR_RXP) != 0UL)) {
            uint8_t b = SPI3_RXDR_BYTE;
            if (rx != NULL) {
                rx[rx_done] = b;
            }
            ++rx_done;
        }
        if ((uint32_t)(g_ns_systick_ms - start_ms) >= timeout_ms) {
            SPI3_IFCR_REG = 0x0FF8UL;
            SPI3_CR1_REG = SPI_CR1_SSI;
            return -2;
        }
    }

    while (((SPI3_SR_REG & SPI_SR_EOT) == 0UL)) {
        if ((uint32_t)(g_ns_systick_ms - start_ms) >= timeout_ms) {
            SPI3_IFCR_REG = 0x0FF8UL;
            SPI3_CR1_REG = SPI_CR1_SSI;
            return -2;
        }
    }

    SPI3_IFCR_REG = 0x0FF8UL;
    SPI3_CR1_REG = SPI_CR1_SSI;
    return 0;
}

void SdSpiPortCsHigh(void) {
    sd_spi3_ensure_ready();
    GPIOE_REGS->BSRR = (1UL << 14U);
}

void SdSpiPortCsLow(void) {
    sd_spi3_ensure_ready();
    GPIOE_REGS->BSRR = (1UL << (14U + 16U));
}

uint8_t SdSpiPortTxrx(uint8_t data) {
    uint8_t rx = 0xFFU;
    (void)sd_spi3_xfer(&data, &rx, 1U, 20UL);
    return rx;
}

uint32_t SdSpiPortTickMs(void) {
    return g_ns_systick_ms;
}

void SdSpiPortDelayMs(uint32_t ms) {
    uint32_t start = g_ns_systick_ms;
    while ((uint32_t)(g_ns_systick_ms - start) < ms) {
        __asm volatile("nop");
    }
}

int SdSpiPortTxrxDma(const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms) {
    (void)tx;
    (void)rx;
    (void)len;
    (void)timeout_ms;
    return -2;
}

int SdSpiPortReceive(uint8_t *buf, uint16_t len, uint32_t timeout_ms) {
    if (buf == NULL || len == 0U) {
        return -1;
    }
    return sd_spi3_xfer(NULL, buf, len, timeout_ms);
}

int SdSpiPortTransmit(const uint8_t *buf, uint16_t len, uint32_t timeout_ms) {
    if (buf == NULL || len == 0U) {
        return -1;
    }
    return sd_spi3_xfer(buf, NULL, len, timeout_ms);
}

void SdSpiPortSetSpeed(SdSpiPortSpeed speed) {
    uint32_t target_mbr = (speed == SD_SPI_PORT_SPEED_FAST) ? 2UL : 7UL; /* /8=8MHz or /256=250kHz */
    if (!s_spi3_inited || s_spi3_mbr != target_mbr) {
        sd_spi3_hw_init(target_mbr);
    }
}
