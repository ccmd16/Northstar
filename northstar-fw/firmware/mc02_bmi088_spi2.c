#include "stm32h723_mc02_regs.h"
#include "northstar/ns_balance.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/*
 * Bare-metal BMI088 SPI2 driver for DM-MC02-H7 (verified from mc02-h7-schematic.pdf U18):
 *   SPI2_SCK  = PB13 (AF5)
 *   SPI2_MOSI = PC1  (AF5)
 *   SPI2_MISO = PC2  (AF5)
 *   ACC_CSB1  = PC0  (GPIO Output, active low)
 *   GYRO_CSB2 = PC3  (GPIO Output, active low)
 */

#define GPIOB_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)
#define RCC_APB1LENR_REG NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_SPI2EN (1UL << 14)
#define RCC_AHB4ENR_GPIOBEN (1UL << 1)

#define SPI2_BASE_ADDR 0x40003800UL
#define SPI2_CR1_REG NS_REG32(SPI2_BASE_ADDR + 0x00UL)
#define SPI2_CR2_REG NS_REG32(SPI2_BASE_ADDR + 0x04UL)
#define SPI2_CFG1_REG NS_REG32(SPI2_BASE_ADDR + 0x08UL)
#define SPI2_CFG2_REG NS_REG32(SPI2_BASE_ADDR + 0x0CUL)
#define SPI2_SR_REG NS_REG32(SPI2_BASE_ADDR + 0x14UL)
#define SPI2_IFCR_REG NS_REG32(SPI2_BASE_ADDR + 0x18UL)
#define SPI2_TXDR_BYTE (*(volatile uint8_t *)(uintptr_t)(SPI2_BASE_ADDR + 0x20UL))
#define SPI2_RXDR_BYTE (*(volatile uint8_t *)(uintptr_t)(SPI2_BASE_ADDR + 0x30UL))

#define SPI_CR1_SPE (1UL << 0)
#define SPI_CR1_CSTART (1UL << 9)
#define SPI_CR1_SSI (1UL << 12)
#define SPI_SR_RXP (1UL << 0)
#define SPI_SR_TXP (1UL << 1)
#define SPI_SR_EOT (1UL << 3)

static void ns_delay_cycles(volatile uint32_t n) {
    while (n-- > 0UL) {
        __asm volatile("nop");
    }
}

static void ns_acc_cs(bool low) {
    GPIOC_REGS->BSRR = low ? (1UL << (0U + 16U)) : (1UL << 0U);
}

static void ns_gyro_cs(bool low) {
    GPIOC_REGS->BSRR = low ? (1UL << (3U + 16U)) : (1UL << 3U);
}

/* Do not publish a fresh attitude timestamp after a timed-out SPI transaction. */
static bool g_spi_failed;

static uint8_t ns_spi2_xfer_byte(uint8_t tx) {
    if (g_spi_failed)
        return 0U;
    uint32_t guard = 2048UL;
    SPI2_CR2_REG = 1UL; /* TSIZE = 1 byte */
    SPI2_CR1_REG |= (SPI_CR1_SPE | SPI_CR1_SSI);
    SPI2_CR1_REG |= SPI_CR1_CSTART;
    while (((SPI2_SR_REG & SPI_SR_TXP) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    if (guard == 0UL)
        goto timeout;
    SPI2_TXDR_BYTE = tx;
    guard = 2048UL;
    while (((SPI2_SR_REG & SPI_SR_RXP) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    if (guard == 0UL)
        goto timeout;
    uint8_t rx = SPI2_RXDR_BYTE;
    guard = 2048UL;
    while (((SPI2_SR_REG & SPI_SR_EOT) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    if (guard == 0UL)
        goto timeout;
    SPI2_IFCR_REG = (1UL << 3) | (1UL << 4); /* Clear EOTC & TXTFC */
    SPI2_CR1_REG &= ~SPI_CR1_SPE;
    return rx;
timeout:
    g_spi_failed = true;
    SPI2_CR1_REG &= ~SPI_CR1_SPE;
    SPI2_IFCR_REG = (1UL << 3) | (1UL << 4);
    return 0U;
}

static void ns_bmi_write_reg(bool is_gyro, uint8_t reg, uint8_t val) {
    if (is_gyro)
        ns_gyro_cs(true);
    else
        ns_acc_cs(true);
    (void)ns_spi2_xfer_byte((uint8_t)(reg & 0x7FU));
    (void)ns_spi2_xfer_byte(val);
    if (is_gyro)
        ns_gyro_cs(false);
    else
        ns_acc_cs(false);
    ns_delay_cycles(400UL);
}

static void ns_bmi_read_burst(bool is_gyro, uint8_t reg, uint8_t *buf, uint32_t len) {
    uint32_t i;
    if (is_gyro)
        ns_gyro_cs(true);
    else
        ns_acc_cs(true);
    (void)ns_spi2_xfer_byte((uint8_t)(reg | 0x80U));
    if (!is_gyro) {
        /* BMI088 Accelerometer SPI read requires 1 dummy byte before data */
        (void)ns_spi2_xfer_byte(0x00U);
    }
    for (i = 0UL; i < len; ++i) {
        buf[i] = ns_spi2_xfer_byte(0x00U);
    }
    if (is_gyro)
        ns_gyro_cs(false);
    else
        ns_acc_cs(false);
}

typedef struct {
    bool initialized;
    bool bias_ready;
    uint32_t bias_count;
    double bias_sum_dps[3];
    double pitch_rad;
    double roll_rad;
    double gyro_bias_dps[3];
    uint8_t pitch_gyro_axis; /* 0=X (real Northstar chassis map [-2,1,3]), 1=Y */
    int8_t pitch_sign;       /* +1 or -1 */
    uint64_t last_us;
} ns_bmi088_filter_t;

static ns_bmi088_filter_t g_bmi;

bool ns_mc02_bmi088_init(void) {
    uint8_t acc_id = 0U, gyro_id = 0U;
    g_spi_failed = false;

    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN);
    /* Select per_ck (HSI 64 MHz) as SPI123 kernel clock (RCC_D2CCIP1R[14:12] = 0b100);
     * default 0b000 is PLL1Q which is OFF when running directly on 64 MHz HSI! */
    RCC_D2CCIP1R_REG = (RCC_D2CCIP1R_REG & ~(7UL << 12U)) | (4UL << 12U);
    RCC_APB1LENR_REG |= RCC_APB1LENR_SPI2EN;
    (void)RCC_APB1LENR_REG;

    /* CS pins PC0 (ACC), PC3 (GYRO) -> Output Push-Pull HIGH */
    GPIOC_REGS->BSRR = (1UL << 0U) | (1UL << 3U);
    GPIOC_REGS->MODER = (GPIOC_REGS->MODER & ~((3UL << 0U) | (3UL << 6U))) | ((1UL << 0U) | (1UL << 6U));

    /* PB13 = SPI2_SCK (AF5), PC1 = SPI2_MOSI (AF5), PC2 = SPI2_MISO (AF5) */
    GPIOB_REGS->AFRH = (GPIOB_REGS->AFRH & ~(0xFUL << 20U)) | (5UL << 20U);
    GPIOB_REGS->MODER = (GPIOB_REGS->MODER & ~(3UL << 26U)) | (2UL << 26U);
    GPIOC_REGS->AFRL = (GPIOC_REGS->AFRL & ~((0xFUL << 4U) | (0xFUL << 8U))) | ((5UL << 4U) | (5UL << 8U));
    GPIOC_REGS->MODER = (GPIOC_REGS->MODER & ~((3UL << 2U) | (3UL << 4U))) | ((2UL << 2U) | (2UL << 4U));

    /* SPI2 Master, 8-bit frame, Mode 0, Baud /32 (~2 MHz from 64 MHz) */
    SPI2_CR1_REG = SPI_CR1_SSI;
    SPI2_CFG1_REG = (4UL << 28U) | 7UL;          /* MBR=/32, DSIZE=8-bit */
    SPI2_CFG2_REG = (1UL << 26U) | (1UL << 22U); /* SSM=1, MASTER=1 */

    /* Dummy read on ACC switches BMI088 Accel into SPI mode */
    ns_bmi_read_burst(false, 0x00U, &acc_id, 1UL);
    ns_delay_cycles(40000UL);
    ns_bmi_read_burst(false, 0x00U, &acc_id, 1UL);
    ns_bmi_read_burst(true, 0x00U, &gyro_id, 1UL);

    /* Enable Accel: normal mode (0x7D=0x04, 0x7C=0x00 active), +/-6g (0x41=0x01), 800Hz (0x40=0xAB) */
    ns_bmi_write_reg(false, 0x7DU, 0x04U);
    ns_delay_cycles(40000UL);
    ns_bmi_write_reg(false, 0x7CU, 0x00U);
    ns_delay_cycles(40000UL);
    ns_bmi_write_reg(false, 0x41U, 0x01U);
    ns_bmi_write_reg(false, 0x40U, 0xABU);

    /* Enable Gyro: +/-2000 dps (0x0F=0x00), 1000Hz BW 116Hz (0x10=0x02), normal (0x11=0x00) */
    ns_bmi_write_reg(true, 0x0FU, 0x00U);
    ns_bmi_write_reg(true, 0x10U, 0x02U);
    ns_bmi_write_reg(true, 0x11U, 0x00U);

    /* Real Northstar mounting (map [-2, 1, 3]): chassis +X = sensor -Y, chassis +Y (pitch) = sensor +X */
    g_bmi.pitch_gyro_axis = 0U;
    g_bmi.pitch_sign = +1;
    g_bmi.bias_ready = false;
    g_bmi.bias_count = 0UL;
    g_bmi.bias_sum_dps[0] = 0.0;
    g_bmi.bias_sum_dps[1] = 0.0;
    g_bmi.bias_sum_dps[2] = 0.0;
    g_bmi.initialized = (!g_spi_failed && acc_id == 0x1EU && gyro_id == 0x0FU);
    return g_bmi.initialized;
}

void ns_mc02_bmi088_set_axis(uint8_t pitch_gyro_axis, int8_t pitch_sign) {
    g_bmi.pitch_gyro_axis = (pitch_gyro_axis <= 1U) ? pitch_gyro_axis : 1U;
    g_bmi.pitch_sign = (pitch_sign < 0) ? -1 : +1;
}

bool ns_mc02_bmi088_poll(uint64_t now_us, ns_imu_sample_t *out) {
    uint8_t abuf[6], gbuf[6];
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    double ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;
    double acc_pitch_rad, acc_roll_rad, dt_s;
    double pitch_rate_dps;

    if (!g_bmi.initialized || out == NULL) {
        if (out != NULL)
            out->valid = false;
        return false;
    }

    g_spi_failed = false;
    ns_bmi_read_burst(false, 0x12U, abuf, 6UL);
    ns_bmi_read_burst(true, 0x02U, gbuf, 6UL);

    if (g_spi_failed) {
        out->valid = false;
        return false;
    }
    ax_r = (int16_t)(((uint16_t)abuf[1] << 8) | abuf[0]);
    ay_r = (int16_t)(((uint16_t)abuf[3] << 8) | abuf[2]);
    az_r = (int16_t)(((uint16_t)abuf[5] << 8) | abuf[4]);
    gx_r = (int16_t)(((uint16_t)gbuf[1] << 8) | gbuf[0]);
    gy_r = (int16_t)(((uint16_t)gbuf[3] << 8) | gbuf[2]);
    gz_r = (int16_t)(((uint16_t)gbuf[5] << 8) | gbuf[4]);

    /* Exact scales verified against 07-bmi088-accel.csv (+/-6g) & 07-bmi088-gyro.csv (+/-2000 dps) */
    ax_g = ((double)ax_r) / (32768.0 / 6.0);
    ay_g = ((double)ay_r) / (32768.0 / 6.0);
    az_g = ((double)az_r) / (32768.0 / 6.0);

    gx_dps = ((double)gx_r) / (32768.0 / 2000.0);
    gy_dps = ((double)gy_r) / (32768.0 / 2000.0);
    gz_dps = ((double)gz_r) / (32768.0 / 2000.0);

    double acc_norm = sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);

    /* Startup 1.0 s static gyro bias calibration (500 samples @ 500 Hz) */
    if (!g_bmi.bias_ready) {
        if (fabs(acc_norm - 1.0) < 0.08 && (fabs(gx_dps) + fabs(gy_dps) + fabs(gz_dps)) < 15.0) {
            g_bmi.bias_sum_dps[0] += gx_dps;
            g_bmi.bias_sum_dps[1] += gy_dps;
            g_bmi.bias_sum_dps[2] += gz_dps;
            g_bmi.bias_count += 1UL;
            if (g_bmi.bias_count >= 500UL) {
                g_bmi.gyro_bias_dps[0] = g_bmi.bias_sum_dps[0] / 500.0;
                g_bmi.gyro_bias_dps[1] = g_bmi.bias_sum_dps[1] / 500.0;
                g_bmi.gyro_bias_dps[2] = g_bmi.bias_sum_dps[2] / 500.0;
                g_bmi.bias_ready = true;
            }
        } else {
            g_bmi.bias_count = 0UL;
            g_bmi.bias_sum_dps[0] = 0.0;
            g_bmi.bias_sum_dps[1] = 0.0;
            g_bmi.bias_sum_dps[2] = 0.0;
        }
    }

    gx_dps -= g_bmi.gyro_bias_dps[0];
    gy_dps -= g_bmi.gyro_bias_dps[1];
    gz_dps -= g_bmi.gyro_bias_dps[2];

    if (g_bmi.pitch_gyro_axis == 1U) {
        acc_pitch_rad = ((double)g_bmi.pitch_sign) * atan2(-ax_g, sqrt(ay_g * ay_g + az_g * az_g));
        acc_roll_rad = atan2(ay_g, az_g);
        pitch_rate_dps = ((double)g_bmi.pitch_sign) * gy_dps;
    } else {
        acc_pitch_rad = ((double)g_bmi.pitch_sign) * atan2(ay_g, sqrt(ax_g * ax_g + az_g * az_g));
        acc_roll_rad = atan2(-ax_g, az_g);
        pitch_rate_dps = ((double)g_bmi.pitch_sign) * gx_dps;
    }

    if (g_bmi.last_us == 0ULL) {
        g_bmi.pitch_rad = acc_pitch_rad;
        g_bmi.roll_rad = acc_roll_rad;
    } else {
        dt_s = ((double)(now_us - g_bmi.last_us)) * 1e-6;
        if (dt_s > 0.0 && dt_s < 0.05) {
            /* Always integrate gyro; fuse accel slowly (tau ~1.3s) ONLY when |acc_norm - 1g| < 0.08g
             * so horizontal wheel acceleration during balance never corrupts pitch! */
            g_bmi.pitch_rad += (pitch_rate_dps * NS_DEG_TO_RAD) * dt_s;
            if (fabs(acc_norm - 1.0) < 0.08) {
                g_bmi.pitch_rad += 0.0015 * (acc_pitch_rad - g_bmi.pitch_rad);
                g_bmi.roll_rad += 0.0015 * (acc_roll_rad - g_bmi.roll_rad);
            }
        }
    }
    g_bmi.last_us = now_us;

    out->valid = g_bmi.bias_ready;
    out->timestamp_us = now_us;
    out->pitch_rad = g_bmi.pitch_rad;
    out->pitch_rate_rad_s = pitch_rate_dps * NS_DEG_TO_RAD;
    out->roll_rad = g_bmi.roll_rad;
    out->yaw_rate_rad_s = gz_dps * NS_DEG_TO_RAD;
    return true;
}
