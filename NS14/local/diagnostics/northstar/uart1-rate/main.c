/* 临时串口测试，只通过 UART1 发送，速率请求来自调试器。不使用 CAN。 */
#include <errno.h>
#include <soc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

static const struct device *const serial = DEVICE_DT_GET(DT_NODELABEL(usart1));
volatile struct
{
    uint32_t magic, request, active, completed, blocks, ticks, clockHz, divider;
    int32_t error;
} RateTest;

bool z_arm_on_enter_cpu_idle(void)
{
    return false;
}

static bool allowed(uint32_t rate)
{
    static const uint32_t speeds[] = {
        115200, 230400, 460800, 500000, 750000, 921600, 1000000, 1200000, 1500000,
        1843200, 2000000, 2400000, 2500000, 3000000, 3750000, 4000000, 5000000,
        6000000, 7500000
    };
    for (int i = 0; i < ARRAY_SIZE(speeds); ++i) {
        if (rate == speeds[i]) {
            return true;
        }
    }
    return false;
}

static int burst(uint32_t rate)
{
    struct uart_config cfg;
    if (!allowed(rate) || uart_config_get(serial, &cfg)) {
        return -EINVAL;
    }
    cfg.baudrate = rate;
    if (uart_configure(serial, &cfg)) {
        return -EIO;
    }
    RateTest.divider = USART1->BRR;
    /* 前 12 字节依次为标识、请求波特率和序号，后面为可复现的字节序列。 */
    uint32_t block[64] = {0x5452534eu, rate};
    uint8_t *bytes = (uint8_t *)block;
    for (size_t i = 12; i < sizeof(block); i++) {
        bytes[i] = (uint8_t)(i * 73u + 41u);
    }
    uint32_t n = 0;
    uint32_t first = k_cycle_get_32();
    uint32_t budget = RateTest.clockHz * 3u;
    do {
        block[2] = n++;
        for (size_t i = 0; i < sizeof(block); ++i) {
            while ((USART1->ISR & USART_ISR_TXE_TXFNF) == 0u) {
                if (k_cycle_get_32() - first > budget + RateTest.clockHz) {
                    return -ETIMEDOUT;
                }
            }
            USART1->TDR = bytes[i];
        }
    } while (k_cycle_get_32() - first < budget);
    while ((USART1->ISR & USART_ISR_TC) == 0u) {
        if (k_cycle_get_32() - first > budget + RateTest.clockHz) {
            return -ETIMEDOUT;
        }
    }
    RateTest.ticks = k_cycle_get_32() - first;
    RateTest.blocks = n;
    cfg.baudrate = 115200;
    return uart_configure(serial, &cfg);
}

int main(void)
{
    const struct device *power = DEVICE_DT_GET(DT_NODELABEL(gpioc));
    const struct device *port = DEVICE_DT_GET(DT_NODELABEL(gpiod));
    if (!device_is_ready(port) || !device_is_ready(power) || !device_is_ready(serial)
        || gpio_pin_configure(port, 1, GPIO_INPUT | GPIO_PULL_UP)
        || gpio_pin_configure(power, 15, GPIO_OUTPUT_HIGH)) {
        RateTest.error = -ENODEV;
        return 1;
    }
    RateTest.clockHz = sys_clock_hw_cycles_per_sec();
    RateTest.magic = 0x52544531u;
    while (true) {
        uint32_t rate = RateTest.request;
        if (rate != 0) {
            RateTest.request = 0;
            RateTest.active = rate;
            RateTest.blocks = 0;
            RateTest.ticks = 0;
            RateTest.error = burst(rate);
            RateTest.active = 0;
            ++RateTest.completed;
        }
        k_sleep(K_MSEC(5));
    }
}
