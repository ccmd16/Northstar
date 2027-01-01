#include "mc02_log_inputs.h"
#include "stm32h723_mc02_regs.h"
#include "fatfs/ff.h"

#define LOG_GPIOB ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)
#define LOG_I2C(off) NS_REG32(0x40005400UL + (off))
#define LOG_ADC(off) NS_REG32(0x40022000UL + (off))
#define I2C_START (1UL << 13)
#define I2C_READ (1UL << 10)
#define I2C_AUTOEND (1UL << 25)
#define RTC_ADDR (0x51UL << 1)
#define ADC_START (1UL << 2)
#define ADC_EOC (1UL << 2)

typedef struct {
    ns_tf_time_t rtc;
    uint8_t status;
    uint32_t updated;
} clock_sample_t;

static clock_sample_t clocks[2];
static volatile uint8_t published;
static uint8_t bootStatus;
static uint32_t lastTry, resetFlags;
static bool adcReady;

static void clockInit(void)
{
    /* MC02 的 PCF8563 与 ARBATOS 共用 PB8、PB9，均为开漏。 */
    RCC_AHB4ENR_REG |= 1UL << 1;
    (void)RCC_AHB4ENR_REG;
    LOG_GPIOB->OTYPER |= 3UL << 8;
    LOG_GPIOB->PUPDR = (LOG_GPIOB->PUPDR & ~(15UL << 16)) | (5UL << 16);
    LOG_GPIOB->AFRH = (LOG_GPIOB->AFRH & ~0xFFUL) | 0x44UL;
    LOG_GPIOB->MODER = (LOG_GPIOB->MODER & ~(15UL << 16)) | (10UL << 16);
    NS_REG32(RCC_BASE_ADDR + 0xE8UL) |= 1UL << 21;
    (void)NS_REG32(RCC_BASE_ADDR + 0xE8UL);
    LOG_I2C(0x00) = 0U;
    /* 上电 PCLK1 为 64 MHz，8 分频，标准模式低于 100 kHz。 */
    LOG_I2C(0x10) = 0x70A22629UL;
    LOG_I2C(0x00) = 1U;
}

static bool clockWait(uint32_t flag, uint32_t started)
{
    for (uint32_t n = 0; n < 50000U; ++n) {
        uint32_t status = LOG_I2C(0x18);
        if ((status & 0x710U) || g_ns_systick_ms - started >= 5U) return false;
        if (status & flag) return true;
    }
    return false;
}

static bool clockRead(uint8_t regs[9], uint32_t started)
{
    LOG_I2C(0x1C) = 0x3F38U;
    if (LOG_I2C(0x18) & (1UL << 15)) return false;
    /* 只写寄存器指针，重复起始后连续读取状态与完整日历，不校时。 */
    LOG_I2C(0x04) = RTC_ADDR | (1UL << 16) | I2C_START;
    if (!clockWait(1UL << 1, started)) return false;
    LOG_I2C(0x28) = 0U;
    if (!clockWait(1UL << 6, started)) return false;
    LOG_I2C(0x04) = RTC_ADDR | (9UL << 16) | I2C_READ | I2C_AUTOEND | I2C_START;
    for (uint8_t i = 0; i < 9U; ++i) {
        if (!clockWait(1UL << 2, started)) return false;
        regs[i] = (uint8_t)LOG_I2C(0x24);
    }
    if (!clockWait(1UL << 5, started)) return false;
    LOG_I2C(0x1C) = 1UL << 5;
    return true;
}

void Mc02ClockPoll(void)
{
    uint32_t now = g_ns_systick_ms;
    uint8_t regs[9];
    if (now - lastTry < (clocks[published].status ? 1000U : 100U)) return;
    lastTry = now;
    bool readOk = clockRead(regs, now);
    if (!readOk) {
        LOG_I2C(0x00) = 0U;
        (void)LOG_I2C(0x00);
        (void)LOG_I2C(0x00);
        LOG_I2C(0x00) = 1U;
    }
    /* 时间与状态一起发布，通信失败时不能让上一份日期看起来仍然有效。 */
    uint8_t next = published ^ 1U;
    clocks[next].status = (uint8_t)TfCheckClock(readOk ? regs : NULL, &clocks[next].rtc);
    clocks[next].updated = now;
    __asm volatile("dmb" ::: "memory");
    published = next;
}

ns_tf_time_t Mc02ClockGet(uint32_t now)
{
    const clock_sample_t *c = &clocks[published];
    __asm volatile("dmb" ::: "memory");
    if (now - c->updated > 1250U) return (ns_tf_time_t){0};
    return c->rtc;
}

uint8_t Mc02ClockStatus(uint32_t now)
{
    const clock_sample_t *c = &clocks[published];
    __asm volatile("dmb" ::: "memory");
    return now - c->updated > 1250U ? TF_RTC_STALE : c->status;
}

uint8_t Mc02ClockBoot(void)
{
    return bootStatus;
}

DWORD get_fattime(void)
{
    ns_tf_time_t t = Mc02ClockGet(g_ns_systick_ms);
    return TfFatTime(&t);
}

static bool powerInit(void)
{
    /* PC4 = ADC1_INP4，只测主板输入分压。校准仅在启动阶段执行。 */
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIOCEN;
    NS_REG32(RCC_BASE_ADDR + 0xD8UL) |= 1UL << 5;
    (void)NS_REG32(RCC_BASE_ADDR + 0xD8UL);
    GPIOC_REGS->MODER |= 3UL << 8;
    GPIOC_REGS->PUPDR &= ~(3UL << 8);
    LOG_ADC(0x308) = 3UL << 16; /* ADC12 同步时钟 HCLK/4 */
    LOG_ADC(0x08) = (1UL << 28) | (1UL << 8);
    for (volatile uint32_t n = 0; n < 2048U; ++n) __asm volatile("nop");
    LOG_ADC(0x08) |= (1UL << 16) | (1UL << 31);
    uint32_t start = g_ns_systick_ms;
    /* H723 线性校准最慢约 165010 个 ADC 时钟，8 MHz 时会超过 20 ms。 */
    while (LOG_ADC(0x08) & (1UL << 31)) {
        if (g_ns_systick_ms - start >= 60U) return false;
    }
    for (volatile uint32_t n = 0; n < 32U; ++n) __asm volatile("nop");
    LOG_ADC(0x0C) = 0U; /* 单次转换，16 位，软件触发 */
    LOG_ADC(0x1C) = 1UL << 4;
    LOG_ADC(0x14) = 5UL << 12; /* 64.5 个采样周期 */
    LOG_ADC(0x30) = 4UL << 6;
    LOG_ADC(0x00) = 1U;
    LOG_ADC(0x08) |= 1U;
    start = g_ns_systick_ms;
    while (!(LOG_ADC(0x00) & 1U)) {
        if (g_ns_systick_ms - start >= 5U) return false;
    }
    return true;
}

void Mc02LogInit(void)
{
    resetFlags = NS_REG32(RCC_BASE_ADDR + 0xD0UL);
    NS_REG32(RCC_BASE_ADDR + 0xD0UL) = 1UL << 16;
    adcReady = powerInit();
    clockInit();
    lastTry = g_ns_systick_ms - 1000U;
    Mc02ClockPoll();
    bootStatus = clocks[published].status;
}

uint32_t Mc02ResetFlags(void)
{
    return resetFlags;
}

void Mc02PowerStart(void)
{
    if (adcReady && !(LOG_ADC(0x08) & ADC_START) && !(LOG_ADC(0x00) & ADC_EOC)) {
        LOG_ADC(0x08) |= ADC_START;
    }
}

void Mc02PowerCollect(ns_tf_power_t *power)
{
    if (adcReady && (LOG_ADC(0x00) & ADC_EOC)) {
        TfPowerSample(power, (uint16_t)LOG_ADC(0x40));
    }
    /* PC15 只表示 5V 开关的控制电平，不能代替接收机端的电压。 */
    power->en5 = (uint8_t)((GPIOC_REGS->ODR >> 15) & 1U);
}
