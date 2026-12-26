/* Host only: map the accessed registers to process memory, never call board main. */
#include <stdio.h>
#include <stdlib.h>
#include "../firmware/stm32h723_mc02_regs.h"
static volatile uint32_t regs[16384];
static ns_gpio_regs_t fake_a, fake_c;
static volatile uint32_t can_ram[SRAMCAN_SIZE_BYTES / 4];
#undef NS_REG32
#define NS_REG32(addr) regs[((addr) & 0xffffU) / 4U]
#undef GPIOA_REGS
#undef GPIOC_REGS
#undef SRAMCAN_BASE_ADDR
#define GPIOA_REGS (&fake_a)
#define GPIOC_REGS (&fake_c)
#define SRAMCAN_BASE_ADDR ((uintptr_t)can_ram)
#define main ns_unused_board_main
#include "../firmware/main_balance_chassis.c"
#undef main
#include "../firmware/mc02_bmi088_spi2.c"

#define CHECK(x)                                                                                           \
    do {                                                                                                   \
        if (!(x)) {                                                                                        \
            fprintf(stderr, "Port test failed on line %d: %s\n", __LINE__, #x);                            \
            return 1;                                                                                      \
        }                                                                                                  \
    } while (0)

static ns_run_mode_t key_request(void) {
    ns_balance_request_t r;
    ns_resolve_request(10, &r);
    return r.requested_mode;
}

static void arm_rc(void) {
    g_rc.valid = true;
    g_rc.ch[0] = g_rc.ch[1] = 992;
    g_rc.ch[6] = 1811;
    g_rc.ch[10] = 172;
    g_rc.ch[4] = 172;
    (void)key_request();
    g_rc.ch[10] = 1811;
    (void)key_request();
    g_rc.ch[4] = 1811;
}

int main(void) {
    fake_a.IDR = 1U << 15;
    arm_rc();
    CHECK(key_request() == NS_RUN_MODE_BALANCE);
    fake_a.IDR = 0;
    ns_serial_command('b');
    CHECK(key_request() == NS_RUN_MODE_PREVIEW);
    fake_a.IDR = 1U << 15;
    CHECK(key_request() == NS_RUN_MODE_PREVIEW);
    arm_rc();
    CHECK(key_request() == NS_RUN_MODE_BALANCE);
    ns_serial_command('x');
    ns_serial_command('h');
    ns_serial_command('1');
    CHECK(key_request() == NS_RUN_MODE_PREVIEW && key_request() == NS_RUN_MODE_PREVIEW);
    arm_rc();
    CHECK(key_request() == NS_RUN_MODE_BALANCE);
    g_rc.ch[10] = 172;
    ns_serial_command('b');
    CHECK(key_request() == NS_RUN_MODE_PREVIEW);
    ns_balance_output_t out = {0};
    out.active_mode = NS_RUN_MODE_BALANCE;
    out.wheel_c620_raw_cmd[0] = 123;
    out.hip_should_enable[2] = true;
    FDCAN_TXFQS(FDCAN1_BASE_ADDR) = 4;
    ns_commit_control(&out);
    CHECK(out.active_mode == NS_RUN_MODE_PREVIEW && (out.lock_reason_mask & NS_LOCK_CAN_TX));
    CHECK(out.wheel_c620_raw_cmd[0] == 0 && !out.hip_should_enable[2]);
    FDCAN_TXFQS(FDCAN1_BASE_ADDR) = 8;
    CHECK(ns_send_control(&out));
    CHECK(can_ram[NS_TXBUF_OFFSET_WORDS] == (0x200UL << 18));
    CHECK(!can_ram[NS_TXBUF_OFFSET_WORDS + 2] && !can_ram[NS_TXBUF_OFFSET_WORDS + 3]);
    FDCAN_TXFQS(FDCAN1_BASE_ADDR) = 8 | (1U << 21);
    CHECK(!ns_send_control(&out));
    FDCAN_TXFQS(FDCAN1_BASE_ADDR) = 8 | (9U << 16);
    CHECK(!ns_send_control(&out));
    ns_imu_sample_t sample = {.valid = true, .timestamp_us = 99};
    g_bmi.initialized = true;
    g_bmi.bias_ready = true;
    SPI2_SR_REG = 0; /* never TX ready, no byte may be read or written */
    CHECK(!ns_mc02_bmi088_poll(1000, &sample));
    CHECK(!sample.valid && sample.timestamp_us == 99 && g_spi_failed);
    out.active_mode = NS_RUN_MODE_BALANCE;
    for (unsigned k = 0; k < 1200; ++k)
        ns_record_transition(10U * k, &out);
    out.active_mode = NS_RUN_MODE_PREVIEW;
    ns_record_transition(11992, &out);
    CHECK(g_trace_count == NS_TRACE_CAP);
    ns_serial_command('e');
    CHECK(g_trace_left == NS_TRACE_CAP);
    CHECK(g_trace[g_trace_cursor].ms == 2010);
    CHECK(g_trace[(g_trace_cursor + NS_TRACE_CAP - 1U) % NS_TRACE_CAP].mode == NS_RUN_MODE_PREVIEW);
    puts("Mock PA15, UART, RC priority, CAN failure and SPI timeout passed.");
    return 0;
}
