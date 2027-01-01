#include "upper_bmi088.h"
#include "ext_imu.h"
#include "main.h"

#include <math.h>
#include <string.h>

/*
 * Onboard BMI088 SPI2 driver & 1000 Hz Mahony AHRS for Upper MC02-H7 (STM32H723VG @ 520 MHz)
 * Verified DM-MC02 pins:
 *   SPI2_SCK  = PB13 (AF5)
 *   SPI2_MOSI = PC1  (AF5)
 *   SPI2_MISO = PC2  (AF5)
 *   ACC_CSB1  = PC0  (GPIO Out)
 *   GYRO_CSB2 = PC3  (GPIO Out)
 */

#define BMI_G              9.80665f
#define BMI_DEG2RAD        0.01745329252f
#define BMI_RAD2DEG        57.295779513f
#define BMI_ACC_SCALE_G    (6.0f / 32768.0f)      /* +/-6g range (0x41 = 0x01) */
#define BMI_GYRO_SCALE_DPS (2000.0f / 32768.0f)   /* +/-2000 dps range (0x0F = 0x00) */

/* Sensor-to-Gimbal mounting matrix (+X forward, +Y left, +Z up).
 * Verified live on Northstar Upper MC02 (2027-01-01):
 *   Pose 1 (Yaw +27.4 deg, Pitch -23.3 deg): acc_raw=(-0.0925, +0.1487, +0.9664)g
 *   Pose 2 (Yaw  -1.3 deg, Pitch +20.2 deg): acc_raw=(-0.0060, -0.5878, +0.7864)g, yaw delta=-28.85 deg
 *   => +X_gimbal = -Y_bmi, +Y_gimbal = +X_bmi, +Z_gimbal = +Z_bmi (det = +1). */
static const float k_bmi_to_gimbal[3][3] = {
    {  0.0f, -1.0f,  0.0f },
    {  1.0f,  0.0f,  0.0f },
    {  0.0f,  0.0f,  1.0f }
};

volatile upper_bmi088_diag_t g_upper_bmi_diag;

static uint32_t s_last_ms = 0U;
static float    s_q0 = 1.0f, s_q1 = 0.0f, s_q2 = 0.0f, s_q3 = 0.0f;
static float    s_ix = 0.0f, s_iy = 0.0f, s_iz = 0.0f;
static float    s_bias_sum[3] = {0.0f, 0.0f, 0.0f};
static float    s_yaw_zero_deg = 0.0f;
static uint8_t  s_quat_inited = 0U;
static uint8_t  s_yaw_zero_set = 0U;

static void bmi_delay_us(uint32_t us)
{
    /* Conservative busy-wait at 520 MHz (~130 loop iterations per us) */
    volatile uint32_t n = us * 130UL;
    while (n-- > 0UL) {
        __NOP();
    }
}

static inline void acc_cs(int low)
{
    GPIOC->BSRR = low ? (1UL << (0U + 16U)) : (1UL << 0U);
}

static inline void gyro_cs(int low)
{
    GPIOC->BSRR = low ? (1UL << (3U + 16U)) : (1UL << 3U);
}

static int spi2_xfer_byte(uint8_t tx, uint8_t *rx_out)
{
    uint32_t guard = 200000UL;
    SPI2->CR2 = 1UL; /* TSIZE = 1 */
    SPI2->CR1 |= (SPI_CR1_SPE | SPI_CR1_SSI);
    SPI2->CR1 |= SPI_CR1_CSTART;
    while (((SPI2->SR & SPI_SR_TXP) == 0UL) && guard > 0UL) { --guard; }
    if (guard == 0UL) {
        SPI2->IFCR = 0x0FF8UL;
        SPI2->CR1 &= ~SPI_CR1_SPE;
        return 0;
    }
    *(volatile uint8_t *)&SPI2->TXDR = tx;
    guard = 200000UL;
    while (((SPI2->SR & SPI_SR_RXP) == 0UL) && guard > 0UL) { --guard; }
    if (guard == 0UL) {
        SPI2->IFCR = 0x0FF8UL;
        SPI2->CR1 &= ~SPI_CR1_SPE;
        return 0;
    }
    uint8_t rx = *(volatile uint8_t *)&SPI2->RXDR;
    guard = 200000UL;
    while (((SPI2->SR & SPI_SR_EOT) == 0UL) && guard > 0UL) { --guard; }
    SPI2->IFCR = 0x0FF8UL;
    SPI2->CR1 &= ~SPI_CR1_SPE;
    if (guard == 0UL) {
        return 0;
    }
    if (rx_out != NULL) {
        *rx_out = rx;
    }
    return 1;
}

static int bmi_write_reg(int is_gyro, uint8_t reg, uint8_t val)
{
    if (is_gyro) { gyro_cs(1); } else { acc_cs(1); }
    int ok = spi2_xfer_byte((uint8_t)(reg & 0x7FU), NULL) &&
             spi2_xfer_byte(val, NULL);
    if (is_gyro) { gyro_cs(0); } else { acc_cs(0); }
    bmi_delay_us(50U);
    return ok;
}

static int bmi_read_burst(int is_gyro, uint8_t reg, uint8_t *buf, uint32_t len)
{
    if (is_gyro) { gyro_cs(1); } else { acc_cs(1); }
    int ok = spi2_xfer_byte((uint8_t)(reg | 0x80U), NULL);
    if (ok && !is_gyro) {
        ok = spi2_xfer_byte(0x00U, NULL); /* BMI088 Accel SPI dummy byte */
    }
    for (uint32_t i = 0UL; ok && i < len; ++i) {
        ok = spi2_xfer_byte(0x00U, &buf[i]);
    }
    if (is_gyro) { gyro_cs(0); } else { acc_cs(0); }
    return ok;
}

static float wrap_deg_f(float a)
{
    while (a >  180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

int UpperBmi088_Init(void)
{
    memset((void *)&g_upper_bmi_diag, 0, sizeof(g_upper_bmi_diag));
    s_last_ms = 0U;
    s_q0 = 1.0f; s_q1 = 0.0f; s_q2 = 0.0f; s_q3 = 0.0f;
    s_ix = s_iy = s_iz = 0.0f;
    s_bias_sum[0] = s_bias_sum[1] = s_bias_sum[2] = 0.0f;
    s_quat_inited = 0U;
    s_yaw_zero_set = 0U;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Select PLL1Q (260 MHz) for SPI123 kernel clock (D2CCIP1R[14:12] = 0) */
    MODIFY_REG(RCC->D2CCIP1R, RCC_D2CCIP1R_SPI123SEL, 0UL);
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* PC0 (ACC_CS), PC3 (GYRO_CS) Push-Pull HIGH */
    GPIOC->BSRR = (1UL << 0U) | (1UL << 3U);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_0 | GPIO_PIN_3;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* PB13=SCK, PC1=MOSI, PC2=MISO (AF5) */
    gpio.Pin       = GPIO_PIN_13;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin       = GPIO_PIN_1 | GPIO_PIN_2;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* SPI2 Master, 8-bit, Mode 0, MBR=/128 -> 260 MHz / 128 = 2.03 MHz */
    SPI2->CR1  = SPI_CR1_SSI;
    SPI2->CFG1 = (6UL << SPI_CFG1_MBR_Pos) | 7UL; /* MBR=/128, DSIZE=8-bit */
    SPI2->CFG2 = SPI_CFG2_SSM | SPI_CFG2_MASTER;

    uint8_t aid = 0U, gid = 0U;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL);
        bmi_delay_us(2000U);
        (void)bmi_write_reg(0, 0x7EU, 0xB6U); /* Accel soft reset */
        (void)bmi_write_reg(1, 0x14U, 0xB6U); /* Gyro soft reset */
        bmi_delay_us(30000U);
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL); /* Dummy read -> SPI mode */
        bmi_delay_us(2000U);
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL);
        (void)bmi_read_burst(1, 0x00U, &gid, 1UL);
        if (aid == 0x1EU && gid == 0x0FU) {
            break;
        }
    }

    g_upper_bmi_diag.acc_id  = aid;
    g_upper_bmi_diag.gyro_id = gid;
    if (aid != 0x1EU || gid != 0x0FU) {
        g_upper_bmi_diag.inited = 0U;
        return 0;
    }

    /* Accel: normal mode, +/-6g, 800 Hz */
    (void)bmi_write_reg(0, 0x7DU, 0x04U);
    bmi_delay_us(2000U);
    (void)bmi_write_reg(0, 0x7CU, 0x00U);
    bmi_delay_us(2000U);
    (void)bmi_write_reg(0, 0x41U, 0x01U);
    (void)bmi_write_reg(0, 0x40U, 0xABU);

    /* Gyro: +/-2000 dps, 1000 Hz BW 116 Hz, normal */
    (void)bmi_write_reg(1, 0x0FU, 0x00U);
    (void)bmi_write_reg(1, 0x10U, 0x02U);
    (void)bmi_write_reg(1, 0x11U, 0x00U);

    g_upper_bmi_diag.inited = 1U;
    return 1;
}

void UpperBmi088_Update(uint32_t now_ms)
{
    if (!g_upper_bmi_diag.inited) {
        return;
    }
    if (s_last_ms != 0U && (now_ms - s_last_ms) < 1U) {
        return;
    }
    float dt_s = (s_last_ms == 0U) ? 0.001f : ((float)(now_ms - s_last_ms) * 0.001f);
    if (dt_s <= 0.0f || dt_s > 0.02f) {
        dt_s = 0.001f;
    }
    s_last_ms = now_ms;

    uint8_t abuf[6], gbuf[6];
    if (!bmi_read_burst(0, 0x12U, abuf, 6UL) || !bmi_read_burst(1, 0x02U, gbuf, 6UL)) {
        return;
    }

    int16_t ax_r = (int16_t)((uint16_t)abuf[0] | ((uint16_t)abuf[1] << 8U));
    int16_t ay_r = (int16_t)((uint16_t)abuf[2] | ((uint16_t)abuf[3] << 8U));
    int16_t az_r = (int16_t)((uint16_t)abuf[4] | ((uint16_t)abuf[5] << 8U));
    int16_t gx_r = (int16_t)((uint16_t)gbuf[0] | ((uint16_t)gbuf[1] << 8U));
    int16_t gy_r = (int16_t)((uint16_t)gbuf[2] | ((uint16_t)gbuf[3] << 8U));
    int16_t gz_r = (int16_t)((uint16_t)gbuf[4] | ((uint16_t)gbuf[5] << 8U));

    float acc_raw[3] = {
        (float)ax_r * BMI_ACC_SCALE_G,
        (float)ay_r * BMI_ACC_SCALE_G,
        (float)az_r * BMI_ACC_SCALE_G
    };
    float gyr_raw[3] = {
        (float)gx_r * BMI_GYRO_SCALE_DPS,
        (float)gy_r * BMI_GYRO_SCALE_DPS,
        (float)gz_r * BMI_GYRO_SCALE_DPS
    };

    for (unsigned k = 0U; k < 3U; ++k) {
        g_upper_bmi_diag.acc_raw_g[k]    = acc_raw[k];
        g_upper_bmi_diag.gyro_raw_dps[k] = gyr_raw[k];
        ext_imu_state.accel_mps2[k]      = acc_raw[k] * BMI_G;
        ext_imu_state.gyro_dps[k]        = gyr_raw[k];
    }
    g_upper_bmi_diag.sample_count++;

    /* Collect 400 stationary samples (~400 ms) for startup gyro bias calibration */
    if (!g_upper_bmi_diag.bias_ready) {
        if (fabsf(gyr_raw[0]) < 8.0f && fabsf(gyr_raw[1]) < 8.0f && fabsf(gyr_raw[2]) < 8.0f) {
            s_bias_sum[0] += gyr_raw[0];
            s_bias_sum[1] += gyr_raw[1];
            s_bias_sum[2] += gyr_raw[2];
            g_upper_bmi_diag.bias_count++;
            if (g_upper_bmi_diag.bias_count >= 400UL) {
                for (unsigned k = 0U; k < 3U; ++k) {
                    g_upper_bmi_diag.gyro_bias_dps[k] = s_bias_sum[k] / 400.0f;
                }
                g_upper_bmi_diag.bias_ready = 1U;
            }
        }
        ext_imu_state.online         = 1U;
        ext_imu_state.attitude_valid = 0U;
        ext_imu_state.last_sample_ms = now_ms;
        ext_imu_state.sample_count   = g_upper_bmi_diag.sample_count;
        return;
    }

    /* Rotate sensor frame -> Gimbal frame (+X forward, +Y left, +Z up) */
    float acc[3], omega_dps[3];
    for (unsigned k = 0U; k < 3U; ++k) {
        const float *m = k_bmi_to_gimbal[k];
        acc[k] = m[0] * acc_raw[0] + m[1] * acc_raw[1] + m[2] * acc_raw[2];
        float g0 = gyr_raw[0] - g_upper_bmi_diag.gyro_bias_dps[0];
        float g1 = gyr_raw[1] - g_upper_bmi_diag.gyro_bias_dps[1];
        float g2 = gyr_raw[2] - g_upper_bmi_diag.gyro_bias_dps[2];
        omega_dps[k] = m[0] * g0 + m[1] * g1 + m[2] * g2;
        ext_imu_state.gimbal_acc_g[k]    = acc[k];
        ext_imu_state.gimbal_gyro_dps[k] = omega_dps[k];
    }

    float anorm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (!s_quat_inited) {
        if (anorm > 0.5f && anorm < 1.5f) {
            float ax = acc[0] / anorm, ay = acc[1] / anorm, az = acc[2] / anorm;
            float roll0  = atan2f(ay, az);
            float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));
            float cr = cosf(0.5f * roll0),  sr = sinf(0.5f * roll0);
            float cp = cosf(0.5f * pitch0), sp = sinf(0.5f * pitch0);
            s_q0 = cr * cp;
            s_q1 = sr * cp;
            s_q2 = cr * sp;
            s_q3 = -sr * sp;
            s_quat_inited = 1U;
        }
    }

    float gx = omega_dps[0] * BMI_DEG2RAD;
    float gy = omega_dps[1] * BMI_DEG2RAD;
    float gz = omega_dps[2] * BMI_DEG2RAD;

    /* Mahony 6-axis AHRS (Kp=1.2, Ki=0.02 when |acc| close to 1g) */
    if (anorm > 0.75f && anorm < 1.25f) {
        float ax = acc[0] / anorm, ay = acc[1] / anorm, az = acc[2] / anorm;
        /* Estimated gravity direction in body frame (row 2 of R_world_body) */
        float vx = 2.0f * (s_q1 * s_q3 - s_q0 * s_q2);
        float vy = 2.0f * (s_q0 * s_q1 + s_q2 * s_q3);
        float vz = 1.0f - 2.0f * (s_q1 * s_q1 + s_q2 * s_q2);

        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        s_ix += 0.02f * ex * dt_s;
        s_iy += 0.02f * ey * dt_s;
        s_iz += 0.02f * ez * dt_s;
        gx += 1.2f * ex + s_ix;
        gy += 1.2f * ey + s_iy;
        gz += 1.2f * ez + s_iz;
    }

    float dq0 = 0.5f * (-s_q1 * gx - s_q2 * gy - s_q3 * gz);
    float dq1 = 0.5f * ( s_q0 * gx + s_q2 * gz - s_q3 * gy);
    float dq2 = 0.5f * ( s_q0 * gy - s_q1 * gz + s_q3 * gx);
    float dq3 = 0.5f * ( s_q0 * gz + s_q1 * gy - s_q2 * gx);
    s_q0 += dq0 * dt_s;
    s_q1 += dq1 * dt_s;
    s_q2 += dq2 * dt_s;
    s_q3 += dq3 * dt_s;

    float qn = sqrtf(s_q0 * s_q0 + s_q1 * s_q1 + s_q2 * s_q2 + s_q3 * s_q3);
    if (qn > 1e-6f) {
        s_q0 /= qn; s_q1 /= qn; s_q2 /= qn; s_q3 /= qn;
    }

    /* Extract world Euler angles matching ext_imu.c conventions:
     *   yaw_deg: CCW positive
     *   pitch_up_deg: nose-up positive (+X pointing up => up[0] > 0) */
    float fx = 1.0f - 2.0f * (s_q2 * s_q2 + s_q3 * s_q3);
    float fy = 2.0f * (s_q1 * s_q2 + s_q0 * s_q3);
    float horizontal = hypotf(fx, fy);
    float up0 = 2.0f * (s_q1 * s_q3 - s_q0 * s_q2);
    float up1 = 2.0f * (s_q2 * s_q3 + s_q0 * s_q1);
    float up2 = 1.0f - 2.0f * (s_q1 * s_q1 + s_q2 * s_q2);

    ext_imu_state.quat[0] = s_q0;
    ext_imu_state.quat[1] = s_q1;
    ext_imu_state.quat[2] = s_q2;
    ext_imu_state.quat[3] = s_q3;

    if (horizontal >= 0.1f) {
        float sin_roll   = up1 / horizontal;
        float cos_roll   = up2 / horizontal;
        float yaw_rate   = (sin_roll * omega_dps[1] + cos_roll * omega_dps[2]) / horizontal;
        float pitch_rate = sin_roll * omega_dps[2] - cos_roll * omega_dps[1];
        float roll_rate  = omega_dps[0] - up0 * yaw_rate;
        float heading    = atan2f(fy, fx) * BMI_RAD2DEG;
        if (!s_yaw_zero_set) {
            s_yaw_zero_deg = heading;
            s_yaw_zero_set = 1U;
        }
        ext_imu_state.yaw_deg       = wrap_deg_f(heading - s_yaw_zero_deg);
        ext_imu_state.pitch_up_deg  = atan2f(up0, horizontal) * BMI_RAD2DEG;
        ext_imu_state.roll_deg      = atan2f(up1, up2) * BMI_RAD2DEG;
        ext_imu_state.raw_roll_deg  = ext_imu_state.roll_deg;
        ext_imu_state.raw_pitch_deg = ext_imu_state.pitch_up_deg;
        ext_imu_state.raw_yaw_deg   = ext_imu_state.yaw_deg;

        float alpha = dt_s / (0.001f + dt_s);
        ext_imu_state.yaw_rate_dps   += alpha * (yaw_rate   - ext_imu_state.yaw_rate_dps);
        ext_imu_state.pitch_rate_dps += alpha * (pitch_rate - ext_imu_state.pitch_rate_dps);
        ext_imu_state.roll_rate_dps  += alpha * (roll_rate  - ext_imu_state.roll_rate_dps);
        ext_imu_state.attitude_valid  = 1U;
    } else {
        ext_imu_state.attitude_valid = 0U;
    }

    ext_imu_state.online         = 1U;
    ext_imu_state.config_status  = EXT_IMU_CFG_OK_921600;
    ext_imu_state.startup_rate_hz = 1000U;
    ext_imu_state.last_sample_ms = now_ms;
    ext_imu_state.sample_count   = g_upper_bmi_diag.sample_count;
}
