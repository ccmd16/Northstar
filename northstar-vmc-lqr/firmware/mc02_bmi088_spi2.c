#include "stm32h723_mc02_regs.h"
#include "northstar/ns_balance.h"
#include "northstar/ns_bmi_pitch.h"
#include "northstar/ns_vmc_lqr.h"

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

#define GPIOB_REGS       ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)
#define RCC_APB1LENR_REG NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_SPI2EN (1UL << 14)
#define RCC_AHB4ENR_GPIOBEN (1UL << 1)

#define SPI2_BASE_ADDR   0x40003800UL
#define SPI2_CR1_REG     NS_REG32(SPI2_BASE_ADDR + 0x00UL)
#define SPI2_CR2_REG     NS_REG32(SPI2_BASE_ADDR + 0x04UL)
#define SPI2_CFG1_REG    NS_REG32(SPI2_BASE_ADDR + 0x08UL)
#define SPI2_CFG2_REG    NS_REG32(SPI2_BASE_ADDR + 0x0CUL)
#define SPI2_SR_REG      NS_REG32(SPI2_BASE_ADDR + 0x14UL)
#define SPI2_IFCR_REG    NS_REG32(SPI2_BASE_ADDR + 0x18UL)
#define SPI2_TXDR_BYTE   (*(volatile uint8_t *)(uintptr_t)(SPI2_BASE_ADDR + 0x20UL))
#define SPI2_RXDR_BYTE   (*(volatile uint8_t *)(uintptr_t)(SPI2_BASE_ADDR + 0x30UL))

#define SPI_CR1_SPE      (1UL << 0)
#define SPI_CR1_CSTART   (1UL << 9)
#define SPI_CR1_SSI      (1UL << 12)
#define SPI_SR_RXP       (1UL << 0)
#define SPI_SR_TXP       (1UL << 1)
#define SPI_SR_EOT       (1UL << 3)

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

static bool ns_spi2_xfer_byte(uint8_t tx, uint8_t *rx_out) {
    uint32_t guard = 100000UL;
    SPI2_CR2_REG = 1UL; /* TSIZE = 1 byte */
    SPI2_CR1_REG |= (SPI_CR1_SPE | SPI_CR1_SSI);
    SPI2_CR1_REG |= SPI_CR1_CSTART;
    while (((SPI2_SR_REG & SPI_SR_TXP) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    if (guard == 0UL) {
        SPI2_IFCR_REG = 0x0FF8UL;
        SPI2_CR1_REG &= ~SPI_CR1_SPE;
        return false;
    }
    SPI2_TXDR_BYTE = tx;
    guard = 100000UL;
    while (((SPI2_SR_REG & SPI_SR_RXP) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    if (guard == 0UL) {
        SPI2_IFCR_REG = 0x0FF8UL;
        SPI2_CR1_REG &= ~SPI_CR1_SPE;
        return false;
    }
    uint8_t rx = SPI2_RXDR_BYTE;
    guard = 100000UL;
    while (((SPI2_SR_REG & SPI_SR_EOT) == 0UL) && (guard > 0UL)) {
        --guard;
    }
    SPI2_IFCR_REG = 0x0FF8UL; /* Clear EOTC, TXTFC, OVR, MODF */
    SPI2_CR1_REG &= ~SPI_CR1_SPE;
    if (guard == 0UL) return false;
    if (rx_out) *rx_out = rx;
    return true;
}

static bool ns_bmi_write_reg(bool is_gyro, uint8_t reg, uint8_t val) {
    bool ok;
    if (is_gyro) ns_gyro_cs(true); else ns_acc_cs(true);
    ok = ns_spi2_xfer_byte((uint8_t)(reg & 0x7FU), NULL) &&
         ns_spi2_xfer_byte(val, NULL);
    if (is_gyro) ns_gyro_cs(false); else ns_acc_cs(false);
    ns_delay_cycles(400UL);
    return ok;
}

static bool ns_bmi_read_burst(bool is_gyro, uint8_t reg, uint8_t *buf, uint32_t len) {
    uint32_t i;
    bool ok;
    if (is_gyro) ns_gyro_cs(true); else ns_acc_cs(true);
    ok = ns_spi2_xfer_byte((uint8_t)(reg | 0x80U), NULL);
    if (ok && !is_gyro) {
        /* BMI088 Accelerometer SPI read requires 1 dummy byte before data */
        ok = ns_spi2_xfer_byte(0x00U, NULL);
    }
    for (i = 0UL; ok && i < len; ++i) {
        ok = ns_spi2_xfer_byte(0x00U, &buf[i]);
    }
    if (is_gyro) ns_gyro_cs(false); else ns_acc_cs(false);
    return ok;
}

typedef struct {
    bool     initialized;
    bool     bias_ready;
    bool     quat_ready;
    uint32_t bias_count;
    double   bias_sum_dps[3];
    double   q0, q1, q2, q3; /* Unit body-to-world quaternion (ZYX: yaw, pitch, roll) */
    double   mahony_ix, mahony_iy, mahony_iz;
    double   pitch_rad;
    double   roll_rad;
    double   yaw_rad;
    double   droll_rads;
    double   dpitch_rads;
    double   dyaw_rads;
    double   last_accel_fwd_g;
    double   last_accel_b_g[3];
    double   last_gyro_b_dps[3];
    double   gyro_bias_dps[3];
    uint8_t  pitch_gyro_axis; /* 0=X (real Northstar chassis map [-2,1,3]), 1=Y */
    int8_t   pitch_sign;      /* +1 or -1 */
    uint8_t  acc_zero_cnt;    /* Consecutive all-zero accel reads (ESD/brownout -> I2C reset detector) */
    uint8_t  last_acc_id;
    uint8_t  last_gyro_id;
    uint64_t last_us;
} ns_bmi088_filter_t;

static ns_bmi088_filter_t g_bmi;
static double pitchCorrRad;

/* 由控制中断在每次采样时取走，保留两条日志之间每个控制周期的贡献。 */
double Mc02TakePitchCorrection(void)
{
    double rad = pitchCorrRad;
    pitchCorrRad = 0.0;
    return rad;
}

void ns_mc02_bmi088_get_ids(uint8_t *acc_id, uint8_t *gyro_id) {
    if (acc_id) *acc_id = g_bmi.last_acc_id;
    if (gyro_id) *gyro_id = g_bmi.last_gyro_id;
}

void ns_mc02_bmi088_get_body_raw(double gyro_dps[3], double accel_g[3]) {
    if (gyro_dps) {
        gyro_dps[0] = g_bmi.last_gyro_b_dps[0];
        gyro_dps[1] = g_bmi.last_gyro_b_dps[1];
        gyro_dps[2] = g_bmi.last_gyro_b_dps[2];
    }
    if (accel_g) {
        accel_g[0] = g_bmi.last_accel_b_g[0];
        accel_g[1] = g_bmi.last_accel_b_g[1];
        accel_g[2] = g_bmi.last_accel_b_g[2];
    }
}

bool ns_mc02_bmi088_init(void) {
    uint8_t acc_id = 0U, gyro_id = 0U;

    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN);
    /* Select per_ck (HSI 64 MHz) as SPI123 kernel clock (RCC_D2CCIP1R[14:12] = 0b100);
     * default 0b000 is PLL1Q which is OFF when running directly on 64 MHz HSI! */
    RCC_D2CCIP1R_REG = (RCC_D2CCIP1R_REG & ~(7UL << 12U)) | (4UL << 12U);
    RCC_APB1LENR_REG |= RCC_APB1LENR_SPI2EN;
    (void)RCC_APB1LENR_REG;

    /* CS pins PC0 (ACC), PC3 (GYRO) -> Output Push-Pull HIGH */
    GPIOC_REGS->BSRR = (1UL << 0U) | (1UL << 3U);
    GPIOC_REGS->MODER = (GPIOC_REGS->MODER & ~((3UL << 0U) | (3UL << 6U))) |
                        ((1UL << 0U) | (1UL << 6U));

    /* PB13 = SPI2_SCK (AF5), PC1 = SPI2_MOSI (AF5), PC2 = SPI2_MISO (AF5) */
    GPIOB_REGS->AFRH = (GPIOB_REGS->AFRH & ~(0xFUL << 20U)) | (5UL << 20U);
    GPIOB_REGS->MODER = (GPIOB_REGS->MODER & ~(3UL << 26U)) | (2UL << 26U);
    GPIOC_REGS->AFRL = (GPIOC_REGS->AFRL & ~((0xFUL << 4U) | (0xFUL << 8U))) |
                       ((5UL << 4U) | (5UL << 8U));
    GPIOC_REGS->MODER = (GPIOC_REGS->MODER & ~((3UL << 2U) | (3UL << 4U))) |
                        ((2UL << 2U) | (2UL << 4U));

    /* SPI2 Master, 8-bit frame, Mode 0, Baud /32 (~2 MHz from 64 MHz) */
    SPI2_CR1_REG = SPI_CR1_SSI;
    SPI2_CFG1_REG = (4UL << 28U) | 7UL;               /* MBR=/32, DSIZE=8-bit */
    SPI2_CFG2_REG = (1UL << 26U) | (1UL << 22U);      /* SSM=1, MASTER=1 */

    /* Soft-reset both BMI088 dies + dummy SPI read to wake Accel from I2C mode (up to 3 tries) */
    {
        uint32_t attempt;
        for (attempt = 0UL; attempt < 3UL; ++attempt) {
            ns_bmi_read_burst(false, 0x00U, &acc_id, 1UL);
            ns_delay_cycles(20000UL);
            ns_bmi_write_reg(false, 0x7EU, 0xB6U); /* Accel soft-reset */
            ns_bmi_write_reg(true,  0x14U, 0xB6U); /* Gyro soft-reset */
            ns_delay_cycles(300000UL);             /* ~30 ms settle */
            ns_bmi_read_burst(false, 0x00U, &acc_id, 1UL); /* Dummy read switches Accel to SPI */
            ns_delay_cycles(40000UL);
            ns_bmi_read_burst(false, 0x00U, &acc_id, 1UL);
            ns_bmi_read_burst(true,  0x00U, &gyro_id, 1UL);
            if (acc_id == 0x1EU && gyro_id == 0x0FU) break;
        }
    }
    g_bmi.last_acc_id  = acc_id;
    g_bmi.last_gyro_id = gyro_id;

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
    g_bmi.quat_ready = false;
    g_bmi.q0 = 1.0; g_bmi.q1 = 0.0; g_bmi.q2 = 0.0; g_bmi.q3 = 0.0;
    g_bmi.mahony_ix = 0.0; g_bmi.mahony_iy = 0.0; g_bmi.mahony_iz = 0.0;
    g_bmi.bias_count = 0UL;
    g_bmi.bias_sum_dps[0] = 0.0;
    g_bmi.bias_sum_dps[1] = 0.0;
    g_bmi.bias_sum_dps[2] = 0.0;
    g_bmi.initialized = (acc_id == 0x1EU && gyro_id == 0x0FU);
    return g_bmi.initialized;
}

void ns_mc02_bmi088_set_axis(uint8_t pitch_gyro_axis, int8_t pitch_sign) {
    g_bmi.pitch_gyro_axis = (pitch_gyro_axis <= 1U) ? pitch_gyro_axis : 1U;
    g_bmi.pitch_sign = (pitch_sign < 0) ? -1 : +1;
}

static bool ns_mc02_bmi088_poll(uint64_t now_us, ns_imu_sample_t *out, bool balancing) {
    uint8_t abuf[6], gbuf[6];
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    double ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;
    double ax_b, ay_b, az_b, p_rads, q_rads, r_rads;
    double dt_s;

    if (!g_bmi.initialized || out == NULL) {
        if (out != NULL) out->valid = false;
        return false;
    }

    if (!ns_bmi_read_burst(false, 0x12U, abuf, 6UL) ||
        !ns_bmi_read_burst(true,  0x02U, gbuf, 6UL)) {
        out->valid = false;
        return false;
    }

    ax_r = (int16_t)(((uint16_t)abuf[1] << 8) | abuf[0]);
    ay_r = (int16_t)(((uint16_t)abuf[3] << 8) | abuf[2]);
    az_r = (int16_t)(((uint16_t)abuf[5] << 8) | abuf[4]);
    gx_r = (int16_t)(((uint16_t)gbuf[1] << 8) | gbuf[0]);
    gy_r = (int16_t)(((uint16_t)gbuf[3] << 8) | gbuf[2]);
    gz_r = (int16_t)(((uint16_t)gbuf[5] << 8) | gbuf[4]);

    ax_g = ((double)ax_r) / (32768.0 / 6.0);
    ay_g = ((double)ay_r) / (32768.0 / 6.0);
    az_g = ((double)az_r) / (32768.0 / 6.0);

    gx_dps = ((double)gx_r) / (32768.0 / 2000.0);
    gy_dps = ((double)gy_r) / (32768.0 / 2000.0);
    gz_dps = ((double)gz_r) / (32768.0 / 2000.0);

    double acc_norm = sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);

    /* Impact/brownout auto-recovery: BMI088 Accel powers up in I2C/suspend mode after any power glitch,
     * causing all-zero SPI reads (acc_norm==0) forever. Re-wake Accel SPI while keeping gyro bias! */
    if (acc_norm < 0.15) {
        if (++g_bmi.acc_zero_cnt >= 10U) {
            uint8_t dummy_id = 0U;
            g_bmi.acc_zero_cnt = 0U;
            (void)ns_bmi_read_burst(false, 0x00U, &dummy_id, 1UL);
            (void)ns_bmi_write_reg(false, 0x7DU, 0x04U);
            (void)ns_bmi_write_reg(false, 0x7CU, 0x00U);
            (void)ns_bmi_write_reg(false, 0x41U, 0x01U);
            (void)ns_bmi_write_reg(false, 0x40U, 0xABU);
            (void)ns_bmi_write_reg(true,  0x0FU, 0x00U);
            (void)ns_bmi_write_reg(true,  0x10U, 0x02U);
            (void)ns_bmi_write_reg(true,  0x11U, 0x00U);
            g_bmi.quat_ready = false;
        }
    } else {
        g_bmi.acc_zero_cnt = 0U;
    }

    /* Startup 1.6 s static gyro bias calibration (800 samples @ 500 Hz, tight stationary gate) */
    if (!g_bmi.bias_ready) {
        if (fabs(acc_norm - 1.0) < 0.045 &&
            (fabs(gx_dps) + fabs(gy_dps) + fabs(gz_dps)) < 6.0) {
            g_bmi.bias_sum_dps[0] += gx_dps;
            g_bmi.bias_sum_dps[1] += gy_dps;
            g_bmi.bias_sum_dps[2] += gz_dps;
            g_bmi.bias_count += 1UL;
            if (g_bmi.bias_count >= 800UL) {
                g_bmi.gyro_bias_dps[0] = g_bmi.bias_sum_dps[0] / 800.0;
                g_bmi.gyro_bias_dps[1] = g_bmi.bias_sum_dps[1] / 800.0;
                g_bmi.gyro_bias_dps[2] = g_bmi.bias_sum_dps[2] / 800.0;
                g_bmi.bias_ready = true;
                g_bmi.quat_ready = false; /* Re-init quaternion cleanly from verified stationary gravity */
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

    /* Verified right-handed chassis body frame (X fwd, Y left, Z up):
     *   map [-2, 1, 3]: ax_b = -ay_g, ay_b = +ax_g, az_b = +az_g;
     *                   wx_b = -gy,   wy_b = +gx,   wz_b = +gz */
    if (g_bmi.pitch_gyro_axis == 1U) {
        ax_b = ax_g; ay_b = ay_g; az_b = az_g;
        p_rads = gx_dps * NS_DEG_TO_RAD;
        q_rads = ((double)g_bmi.pitch_sign) * gy_dps * NS_DEG_TO_RAD;
        r_rads = gz_dps * NS_DEG_TO_RAD;
    } else {
        ax_b = -ay_g; ay_b = ax_g; az_b = az_g;
        p_rads = -gy_dps * NS_DEG_TO_RAD;
        q_rads = ((double)g_bmi.pitch_sign) * gx_dps * NS_DEG_TO_RAD;
        r_rads = gz_dps * NS_DEG_TO_RAD;
    }
    g_bmi.last_accel_fwd_g = ax_b;
    g_bmi.last_accel_b_g[0] = ax_b;
    g_bmi.last_accel_b_g[1] = ay_b;
    g_bmi.last_accel_b_g[2] = az_b;
    g_bmi.last_gyro_b_dps[0] = p_rads * NS_RAD_TO_DEG;
    g_bmi.last_gyro_b_dps[1] = q_rads * NS_RAD_TO_DEG;
    g_bmi.last_gyro_b_dps[2] = r_rads * NS_RAD_TO_DEG;

    dt_s = (g_bmi.last_us > 0ULL && now_us > g_bmi.last_us)
               ? (((double)(now_us - g_bmi.last_us)) * 1e-6)
               : 0.0;
    g_bmi.last_us = now_us;

    if (!g_bmi.quat_ready || dt_s >= 0.05) {
        double p0 = atan2(-ax_b, sqrt(ay_b * ay_b + az_b * az_b));
        double r0 = atan2(ay_b, az_b);
        double cp = cos(0.5 * p0), sp = sin(0.5 * p0);
        double cr = cos(0.5 * r0), sr = sin(0.5 * r0);
        g_bmi.q0 = cp * cr;
        g_bmi.q1 = cp * sr;
        g_bmi.q2 = sp * cr;
        g_bmi.q3 = -sp * sr;
        g_bmi.mahony_ix = 0.0; g_bmi.mahony_iy = 0.0; g_bmi.mahony_iz = 0.0;
        g_bmi.quat_ready = (acc_norm > 0.5 && acc_norm < 1.5);
        if (dt_s >= 0.05) {
            out->valid = false;
            return false; /* Codex P0: reject stale >=50 ms gap */
        }
    } else if (dt_s > 0.0) {
        /* 3D Unit-Quaternion Mahony AHRS (Codex fix: ALWAYS keep learned gyro bias active during spin!) */
        double q0 = g_bmi.q0, q1 = g_bmi.q1, q2 = g_bmi.q2, q3 = g_bmi.q3;
        double p_corr = p_rads + g_bmi.mahony_ix;
        double q_corr = q_rads + g_bmi.mahony_iy;
        double r_corr = r_rads + g_bmi.mahony_iz;
        double gx = p_corr, gy = q_corr, gz = r_corr;
        double w_norm = sqrt(p_corr * p_corr + q_corr * q_corr + r_corr * r_corr);

        /* 保留高速旋转与加速度模长保护，俯仰修正单独判断。 */
        if (fabs(acc_norm - 1.0) < 0.08 && w_norm < 2.2 && acc_norm > 0.1) {
            double inv_a = 1.0 / acc_norm;
            double axh = ax_b * inv_a, ayh = ay_b * inv_a, azh = az_b * inv_a;
            double vx = 2.0 * (q1 * q3 - q0 * q2);
            double vy = 2.0 * (q0 * q1 + q2 * q3);
            double vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
            double ex = ayh * vz - azh * vy;
            double ey = azh * vx - axh * vz;
            double ez = axh * vy - ayh * vx;

            bool quiet = (fabs(acc_norm - 1.0) < 0.035 && w_norm < 0.15);
            double kp_acc = quiet ? 1.50 : 0.50;
            double corr = BmiPitchCorrection(balancing, quiet, ey, dt_s, &g_bmi.mahony_iy);
            pitchCorrRad += corr * dt_s;
            if (quiet) {
                g_bmi.mahony_ix += 0.02 * ex * dt_s;
                g_bmi.mahony_iz += 0.02 * ez * dt_s;
                if (g_bmi.mahony_ix >  0.015) g_bmi.mahony_ix =  0.015;
                if (g_bmi.mahony_ix < -0.015) g_bmi.mahony_ix = -0.015;
                if (g_bmi.mahony_iz >  0.015) g_bmi.mahony_iz =  0.015;
                if (g_bmi.mahony_iz < -0.015) g_bmi.mahony_iz = -0.015;
            }
            gx += kp_acc * ex;
            gy += corr;
            gz += kp_acc * ez;
        }

        double dq0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
        double dq1 = 0.5 * ( q0 * gx + q2 * gz - q3 * gy);
        double dq2 = 0.5 * ( q0 * gy - q1 * gz + q3 * gx);
        double dq3 = 0.5 * ( q0 * gz + q1 * gy - q2 * gx);
        q0 += dq0 * dt_s; q1 += dq1 * dt_s; q2 += dq2 * dt_s; q3 += dq3 * dt_s;
        double qn = sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (qn > 1e-9) {
            double inv_q = 1.0 / qn;
            g_bmi.q0 = q0 * inv_q; g_bmi.q1 = q1 * inv_q;
            g_bmi.q2 = q2 * inv_q; g_bmi.q3 = q3 * inv_q;
        }
    }

    /* Extract ZYX Euler angles & exact 3D Euler rates using bias-corrected body rates */
    {
        double q0 = g_bmi.q0, q1 = g_bmi.q1, q2 = g_bmi.q2, q3 = g_bmi.q3;
        double p_c = p_rads + g_bmi.mahony_ix;
        double q_c = q_rads + g_bmi.mahony_iy;
        double r_c = r_rads + g_bmi.mahony_iz;
        double sinp = 2.0 * (q0 * q2 - q3 * q1);
        if (sinp >  1.0) sinp =  1.0;
        if (sinp < -1.0) sinp = -1.0;
        g_bmi.roll_rad  = atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
        g_bmi.pitch_rad = asin(sinp);
        g_bmi.yaw_rad   = atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3));

        double sr = sin(g_bmi.roll_rad), cr = cos(g_bmi.roll_rad);
        double cp = cos(g_bmi.pitch_rad);
        if (fabs(cp) < 0.25) cp = (cp >= 0.0) ? 0.25 : -0.25;
        double tp = sin(g_bmi.pitch_rad) / cp;
        g_bmi.droll_rads  = p_c + tp * (q_c * sr + r_c * cr);
        g_bmi.dpitch_rads = q_c * cr - r_c * sr;
        g_bmi.dyaw_rads   = (q_c * sr + r_c * cr) / cp;
    }

    out->valid = g_bmi.bias_ready && g_bmi.quat_ready;
    out->timestamp_us = now_us;
    out->pitch_rad = g_bmi.pitch_rad;
    out->pitch_rate_rad_s = g_bmi.dpitch_rads;
    out->roll_rad = g_bmi.roll_rad;
    out->yaw_rate_rad_s = g_bmi.dyaw_rads;
    return true;
}

bool ns_mc02_bmi088_poll_vmc(uint64_t now_us, ns_vmc_imu_t *out, bool balancing) {
    ns_imu_sample_t base;
    if (out == NULL) return false;
    if (!ns_mc02_bmi088_poll(now_us, &base, balancing)) {
        out->valid = false;
        return false;
    }

    out->valid            = base.valid;
    out->timestamp_us     = base.timestamp_us;
    out->pitch_rad        = base.pitch_rad;
    out->pitch_rate_rad_s = base.pitch_rate_rad_s;
    out->roll_rad         = base.roll_rad;
    out->roll_rate_rad_s  = g_bmi.droll_rads;
    out->yaw_rad          = g_bmi.yaw_rad;
    out->yaw_rate_rad_s   = base.yaw_rate_rad_s;
    /* Gravity-compensated forward linear acceleration (+X forward, m/s^2) */
    out->accel_fwd_mps2   = 9.80665 * (g_bmi.last_accel_fwd_g + sin(base.pitch_rad));
    return true;
}
