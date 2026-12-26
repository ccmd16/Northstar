#include "stm32h723_mc02_regs.h"

#include "northstar/ns_balance.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"

#include <string.h>

/* Northstar MC02 chassis. CH11 master + CH5 wheel control.
 * PA15 or serial x latches an inhibit until master has returned low.
 * Serial service: d = original balance data, e = 100 Hz diagnostic trace,
 * 1..6 = single pulse only on an isolated bench without an RC session. */

#define NS_RXF0_ELEMENTS 64UL
#define NS_RXF0_WORDS_PER_EL 4UL
#define NS_TXBUF_OFFSET_WORDS 256UL /* 0x400 byte offset in SRAMCAN */
#define NS_TXBUF_COUNT 8UL
#define NS_TXBUF_WORDS_PER_EL 4UL

#define USART_CR1_RE (1UL << 2)
#define USART_CR1_FIFOEN (1UL << 29)
#define USART_ISR_RXNE (1UL << 5)
#define USART1_RDR_REG NS_REG32(USART1_BASE_ADDR + 0x24UL)

/* UART7 (0x40007800) - PE7 RX (AF7), 420000 8N1 ELRS CRSF receiver */
#define RCC_AHB4ENR_GPIOEEN (1UL << 4)
#define RCC_APB1LENR_REG NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_UART7EN (1UL << 30)
#define GPIOE_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define UART7_BASE_ADDR 0x40007800UL
#define UART7_CR1_REG NS_REG32(UART7_BASE_ADDR + 0x00UL)
#define UART7_BRR_REG NS_REG32(UART7_BASE_ADDR + 0x0CUL)
#define UART7_ISR_REG NS_REG32(UART7_BASE_ADDR + 0x1CUL)
#define UART7_ICR_REG NS_REG32(UART7_BASE_ADDR + 0x20UL)
#define UART7_RDR_REG NS_REG32(UART7_BASE_ADDR + 0x24UL)

extern bool ns_mc02_bmi088_init(void);
extern void ns_mc02_bmi088_set_axis(uint8_t pitch_gyro_axis, int8_t pitch_sign);
extern bool ns_mc02_bmi088_poll(uint64_t now_us, ns_imu_sample_t *out);

__attribute__((section(".ns_swd_mailbox"), used)) volatile ns_swd_mailbox_t g_ns_swd_mailbox;

volatile uint32_t g_ns_systick_ms = 0UL;

/* Live SWD-writable control/tuning struct (inspectable/writable over Horco SWD without reflashing) */
typedef struct {
    uint32_t magic;                 /* 0x4354524C "CTRL" */
    uint32_t req_mode;              /* 0=PREVIEW, 1=AXIS_VERIFY, 2=HIP_HOLD, 3=BALANCE */
    uint32_t axis_verify_ch;        /* 0..5 */
    int32_t axis_verify_dir;        /* +1 or -1 */
    uint32_t clear_faults_trigger;  /* Write 1 to pulse 0xFB on J3..J6 in PREVIEW */
    uint32_t zero_imu_trim_trigger; /* Write 1 to capture pitch_zero_trim_rad in PREVIEW */
    float stand_target_sw_deg[4];
    float hip_kp;
    float hip_kd;
    float lqr_k_theta;
    float lqr_k_dtheta;
    float lqr_k_vel;
    float lqr_k_pos;
    float wheel_max_amps;
    /* Live telemetry mirror for SWD scripts */
    uint32_t active_mode;
    uint32_t lock_reason_mask;
    float pitch_deg;
    float pitch_rate_dps;
    float hip_meas_sw_deg[4];
    float hip_target_sw_deg[4];
    float wheel_preview_amps[2];
    float wheel_out_amps[2];
} ns_live_ctrl_t;

volatile ns_live_ctrl_t g_ns_live_ctrl;

static ns_vehicle_config_t g_cfg;
static ns_diag_context_t g_diag;
static ns_balance_params_t g_params;
static ns_balance_state_t g_bal_state;
static ns_imu_sample_t g_imu;
static bool g_stop_pending, g_axis_pending;
static ns_balance_rc_t g_rc;
static struct {
    uint8_t buf[64], idx;
    uint32_t last_byte_ms;
} g_parser;

/* On-board 200-frame (10 s @ 20 Hz) BALANCE flight recorder (survives disarm; send 'd' on COM22 to dump) */
typedef struct {
    uint32_t t_ms;
    int16_t p_d10;
    int16_t dp_d10;
    int16_t v_mms;
    int16_t out_l_d10;
    int16_t out_r_d10;
    int16_t rpm_l;
    int16_t rpm_r;
} ns_bal_log_t;

#define NS_BAL_LOG_CAP 200U
static ns_bal_log_t g_bal_log[NS_BAL_LOG_CAP];
static uint16_t g_bal_log_count = 0U;
static uint16_t g_bal_log_head = 0U;
static uint32_t g_bal_log_last_ms = 0U;
static bool g_bal_was_active = false;
static uint16_t g_dump_rem = 0U;
static uint16_t g_dump_idx = 0U;

void SysTick_Handler(void) {
    g_ns_systick_ms += 1UL;
}

void ns_board_force_safe_io(void) {
    uint32_t moder;
    RCC_AHB4ENR_REG |=
        (RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOHEN);
    (void)RCC_AHB4ENR_REG;

    /* PC13=0 (OUT2 off), PC14=0 (OUT1 off), PC15=1 (5V peripheral rail on) */
    GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U)) | (1UL << 15U);
    moder = GPIOC_REGS->MODER;
    moder &= ~((3UL << 26U) | (3UL << 28U) | (3UL << 30U));
    moder |= ((1UL << 26U) | (1UL << 28U) | (1UL << 30U));
    GPIOC_REGS->MODER = moder;

    /* PA15 USER_KEY input with pull-up (active low -> instant disarm) */
    GPIOA_REGS->MODER &= ~(3UL << 30U);
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~(3UL << 30U)) | (1UL << 30U);
}

static bool ns_fdcan1_init_normal_1mbps(void) {
    uint32_t timeout, i;
    volatile uint32_t *msg_ram = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;

    /* PD0 (CAN1_RX) & PD1 (CAN1_TX) -> AF9, Pull-Up */
    GPIOD_REGS->AFRL = (GPIOD_REGS->AFRL & ~0xFFUL) | 0x99UL;
    GPIOD_REGS->PUPDR = (GPIOD_REGS->PUPDR & ~0x0FUL) | 0x05UL;
    GPIOD_REGS->MODER = (GPIOD_REGS->MODER & ~0x0FUL) | 0x0AUL;

    RCC_CR_REG |= RCC_CR_HSEON;
    timeout = 2000000UL;
    while (((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) && (timeout > 0UL))
        --timeout;
    if ((RCC_CR_REG & RCC_CR_HSERDY) == 0UL)
        return false;

    RCC_D2CCIP1R_REG &= ~(3UL << 28U); /* HSE 24 MHz */
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;

    FDCAN_CCCR(FDCAN2_BASE_ADDR) |= FDCAN_CCCR_INIT;
    FDCAN_CCCR(FDCAN3_BASE_ADDR) |= FDCAN_CCCR_INIT;

    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_INIT;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) && (timeout > 0UL))
        --timeout;
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_CCE;

    for (i = 0UL; i < (SRAMCAN_SIZE_BYTES / 4UL); ++i)
        msg_ram[i] = 0UL;

    /* 24 MHz / 24 tq = 1,000,000 bps (Classic Standard CAN) */
    FDCAN_NBTP(FDCAN1_BASE_ADDR) = (3UL << 25U) | (0UL << 16U) | (18UL << 8U) | 3UL;
    FDCAN_GFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_SIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_XIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_RXESC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_TXESC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_RXF0C(FDCAN1_BASE_ADDR) = (NS_RXF0_ELEMENTS << 16U) | 0UL;
    /* Dedicated TX FIFO of 8 classic 8-byte elements at word offset 256 (byte offset 0x400) */
    FDCAN_TXBC(FDCAN1_BASE_ADDR) = (NS_TXBUF_COUNT << 24U) | (NS_TXBUF_OFFSET_WORDS << 2U);

    FDCAN_CCCR(FDCAN1_BASE_ADDR) = 0x00000000UL; /* Normal Classic CAN, INIT=0 */
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) && (timeout > 0UL))
        --timeout;
    return ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL);
}

static bool ns_fdcan1_tx_frame(const ns_can_frame_t *f) {
    uint32_t txfqs = FDCAN_TXFQS(FDCAN1_BASE_ADDR);
    uint32_t put_idx;
    volatile uint32_t *el;
    uint32_t w2, w3;

    if ((txfqs & (1UL << 21U)) != 0UL || !(txfqs & 0x3FU)) { /* FIFO full */
        return false;
    }
    put_idx = (txfqs >> 16U) & 0x1FUL;
    if (put_idx >= NS_TXBUF_COUNT)
        return false;
    el = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR + NS_TXBUF_OFFSET_WORDS +
         (put_idx * NS_TXBUF_WORDS_PER_EL);

    w2 = ((uint32_t)f->data[0]) | ((uint32_t)f->data[1] << 8U) | ((uint32_t)f->data[2] << 16U) |
         ((uint32_t)f->data[3] << 24U);
    w3 = ((uint32_t)f->data[4]) | ((uint32_t)f->data[5] << 8U) | ((uint32_t)f->data[6] << 16U) |
         ((uint32_t)f->data[7] << 24U);

    el[0] = ((f->can_id & 0x7FFUL) << 18U);
    el[1] = (((uint32_t)(f->dlc & 0x0FU)) << 16U);
    el[2] = w2;
    el[3] = w3;
    FDCAN_TXBAR(FDCAN1_BASE_ADDR) = (1UL << put_idx);
    return true;
}

static void ns_fdcan1_drain_rx(uint64_t now_us) {
    volatile const uint32_t *fifo = (volatile const uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    uint32_t guard = NS_RXF0_ELEMENTS;
    while (guard-- > 0UL) {
        uint32_t rxf0s = FDCAN_RXF0S(FDCAN1_BASE_ADDR);
        uint32_t get_idx;
        volatile const uint32_t *el;
        ns_can_frame_t f;
        uint32_t r0, r1, w2, w3;
        if ((rxf0s & 0x7FUL) == 0UL)
            break;
        get_idx = (rxf0s >> 8U) & 0x3FUL;
        el = fifo + (get_idx * NS_RXF0_WORDS_PER_EL);
        r0 = el[0];
        r1 = el[1];
        w2 = el[2];
        w3 = el[3];
        FDCAN_RXF0A(FDCAN1_BASE_ADDR) = get_idx;

        memset(&f, 0, sizeof(f));
        f.timestamp_us = now_us;
        f.is_extended = ((r0 & (1UL << 30U)) != 0UL);
        f.is_rtr = ((r0 & (1UL << 29U)) != 0UL);
        f.can_id = f.is_extended ? (r0 & 0x1FFFFFFFUL) : ((r0 >> 18U) & 0x7FFUL);
        f.is_fd = ((r1 & (1UL << 21U)) != 0UL);
        f.dlc = (uint8_t)((r1 >> 16U) & 0x0FUL);
        f.data[0] = (uint8_t)(w2 & 0xFFUL);
        f.data[1] = (uint8_t)((w2 >> 8U) & 0xFFUL);
        f.data[2] = (uint8_t)((w2 >> 16U) & 0xFFUL);
        f.data[3] = (uint8_t)((w2 >> 24U) & 0xFFUL);
        f.data[4] = (uint8_t)(w3 & 0xFFUL);
        f.data[5] = (uint8_t)((w3 >> 8U) & 0xFFUL);
        f.data[6] = (uint8_t)((w3 >> 16U) & 0xFFUL);
        f.data[7] = (uint8_t)((w3 >> 24U) & 0xFFUL);
        (void)ns_diag_ingest_frame(&g_diag, &g_cfg, &f, NULL);
    }
}

static void ns_usart1_init_115200_rxtx(void) {
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~(7UL << 3U)) | (3UL << 3U);
    RCC_APB2ENR_REG |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR_REG;
    /* PA9=TX (AF7), PA10=RX (AF7) */
    GPIOA_REGS->AFRH = (GPIOA_REGS->AFRH & ~((0xFUL << 4U) | (0xFUL << 8U))) | ((7UL << 4U) | (7UL << 8U));
    GPIOA_REGS->PUPDR =
        (GPIOA_REGS->PUPDR & ~((3UL << 18U) | (3UL << 20U))) | ((1UL << 18U) | (1UL << 20U));
    GPIOA_REGS->MODER =
        (GPIOA_REGS->MODER & ~((3UL << 18U) | (3UL << 20U))) | ((2UL << 18U) | (2UL << 20U));
    USART1_CR1_REG = 0UL;
    USART1_BRR_REG = 556UL; /* 64MHz / 115200 */
    USART1_CR1_REG = (USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
}

static void ns_uart7_init_420k_crsf_rx(void) {
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIOEEN;
    /* USART234578SEL [2:0] = 0b011 (hsi_ker_ck = 64 MHz) */
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~7UL) | 3UL;
    RCC_APB1LENR_REG |= RCC_APB1LENR_UART7EN;
    (void)RCC_APB1LENR_REG;
    /* PE7 = UART7_RX (AF7, pull-up) */
    GPIOE_REGS->AFRL = (GPIOE_REGS->AFRL & ~(0xFUL << 28U)) | (7UL << 28U);
    GPIOE_REGS->PUPDR = (GPIOE_REGS->PUPDR & ~(3UL << 14U)) | (1UL << 14U);
    GPIOE_REGS->MODER = (GPIOE_REGS->MODER & ~(3UL << 14U)) | (2UL << 14U);
    UART7_CR1_REG = 0UL;
    UART7_BRR_REG = 152UL; /* 64 MHz / 420000 bps = 152.38 */
    UART7_CR1_REG = (USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_UE);
}

static uint8_t ns_crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0U;
    uint8_t i, b;
    for (i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (b = 0U; b < 8U; ++b) {
            crc = (uint8_t)((crc << 1U) ^ ((crc & 0x80U) ? 0xD5U : 0x00U));
        }
    }
    return crc;
}

static void ns_uart7_poll_crsf(uint32_t now_ms) {
    if ((UART7_ISR_REG & 0x0EUL) != 0UL) {
        UART7_ICR_REG = 0x0EUL; /* Clear ORE/NE/FE */
    }
    while ((UART7_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t byte = (uint8_t)(UART7_RDR_REG & 0xFFUL);
        if (g_parser.idx > 0U && (now_ms - g_parser.last_byte_ms) > 3UL) {
            g_parser.idx = 0U;
        }
        g_parser.last_byte_ms = now_ms;
        if (g_parser.idx == 0U && byte != 0xC8U) {
            continue;
        }
        if (g_parser.idx < sizeof(g_parser.buf)) {
            g_parser.buf[g_parser.idx++] = byte;
        } else {
            g_parser.idx = 0U;
            continue;
        }
        if (g_parser.idx < 2U) {
            continue;
        }
        uint8_t flen = g_parser.buf[1];
        if (flen < 2U || flen > 62U) {
            g_parser.idx = 0U;
            continue;
        }
        if (g_parser.idx < (uint8_t)(flen + 2U)) {
            continue;
        }
        g_parser.idx = 0U;
        if (ns_crsf_crc8(&g_parser.buf[2], (uint8_t)(flen - 1U)) != g_parser.buf[flen + 1U]) {
            continue;
        }
        if (g_parser.buf[2] == 0x14U && flen == 12U) {
            g_rc.lq = g_parser.buf[5];
            g_rc.last_lq_ms = now_ms;
            g_rc.lq_seen = true;
        } else if (g_parser.buf[2] == 0x16U && flen == 24U) {
            uint8_t i;
            for (i = 0U; i < 16U; ++i) {
                uint32_t bitpos = (uint32_t)i * 11UL;
                uint32_t bytepos = 3UL + (bitpos >> 3U);
                uint32_t shift = bitpos & 7UL;
                uint32_t bits =
                    (uint32_t)g_parser.buf[bytepos] | ((uint32_t)g_parser.buf[bytepos + 1U] << 8U);
                if (shift > 5UL) {
                    bits |= ((uint32_t)g_parser.buf[bytepos + 2U] << 16U);
                }
                g_rc.ch[i] = (uint16_t)((bits >> shift) & 0x7FFUL);
            }
            g_rc.last_ch_ms = now_ms;
            g_rc.valid = true;
        }
    }
}

/* Reserve a complete 5-frame group before issuing a motion command. */
static bool ns_send_control(const ns_balance_output_t *o) {
    ns_can_frame_t tx;
    if ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) || (FDCAN_TXFQS(FDCAN1_BASE_ADDR) & 0x3FU) < 5U)
        return false;
    for (unsigned i = 0; i < 4; ++i) {
        uint16_t id = (uint16_t)(3U + i);
        if (!o->hip_should_enable[i])
            ns_can_encode_dm_disable(id, &tx);
        else if (o->hip_send_enable[i])
            ns_can_encode_dm_enable(id, &tx);
        else
            ns_can_encode_dm_mit(id, o->hip_preview_raw_pos_rad[i], 0.0, o->hip_cmd_kp[i], o->hip_cmd_kd[i],
                                 o->hip_cmd_tff_nm[i], 12.5, 45.0, 54.0, &tx);
        if (!ns_fdcan1_tx_frame(&tx))
            return false;
    }
    ns_can_encode_c620_0x200(o->wheel_c620_raw_cmd[0], o->wheel_c620_raw_cmd[1], 0, 0, &tx);
    return ns_fdcan1_tx_frame(&tx);
}

static void ns_try_stop_frames(void) {
    ns_can_frame_t tx;
    ns_can_encode_c620_0x200(0, 0, 0, 0, &tx);
    if (!ns_fdcan1_tx_frame(&tx))
        return;
    for (unsigned i = 0; i < 4; ++i) {
        ns_can_encode_dm_disable((uint16_t)(3U + i), &tx);
        if (!ns_fdcan1_tx_frame(&tx))
            return;
    }
}

static void ns_commit_control(ns_balance_output_t *out) {
    if (ns_send_control(out))
        return;
    ns_balance_force_stop(&g_bal_state, out, NS_LOCK_CAN_TX);
    if (!(FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT))
        ns_try_stop_frames();
}

/* Non-blocking USART1 TX ring buffer so 115200 logging NEVER stalls the 500 Hz control loop! */
static char g_tx_ring[512];
static uint16_t g_tx_head = 0U;
static uint16_t g_tx_tail = 0U;

static void ns_uart_tx_pump(void) {
    while (g_tx_tail != g_tx_head && ((USART1_ISR_REG & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART1_TDR_REG = (uint8_t)g_tx_ring[g_tx_tail];
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & 511U);
    }
}

static void ns_uart_puts(const char *s) {
    while (*s != '\0') {
        uint16_t next = (uint16_t)((g_tx_head + 1U) & 511U);
        if (next == g_tx_tail) {
            break; /* Drop silently rather than blocking control loop */
        }
        g_tx_ring[g_tx_head] = *s++;
        g_tx_head = next;
    }
    ns_uart_tx_pump();
}

static void ns_uart_put_i32(int32_t v) {
    char buf[16];
    int i = 0;
    uint32_t u;
    if (v < 0) {
        ns_uart_puts("-");
        u = (uint32_t)(-(v + 1)) + 1UL;
    } else {
        u = (uint32_t)v;
    }
    if (u == 0UL) {
        ns_uart_puts("0");
        return;
    }
    while (u > 0UL && i < 15) {
        buf[i++] = (char)('0' + (u % 10UL));
        u /= 10UL;
    }
    while (i > 0) {
        char c[2] = {buf[--i], '\0'};
        ns_uart_puts(c);
    }
}

static void ns_uart_put_tenths(double val) {
    int32_t t = (int32_t)(val >= 0.0 ? (val * 10.0 + 0.5) : (val * 10.0 - 0.5));
    if (t < 0) {
        ns_uart_puts("-");
        t = -t;
    }
    ns_uart_put_i32(t / 10);
    ns_uart_puts(".");
    ns_uart_put_i32(t % 10);
}

/* Detailed 100 Hz rolling transition log. Preserve the last stop, dump only at rest.
 * Integer units are printed in the header. The original 'd' record stays compatible. */
#define NS_TRACE_CAP 1000U /* ~10 s: includes a full rise or descent */
typedef struct {
    uint32_t ms;
    uint16_t mode, lock, wait, enabled, limited;
    int16_t u, mix, pitch, rate, velocity, ref, yaw_ref, trim;
    int16_t current[2], actual[2], err[4], tq[4];
} ns_trace_t;
static ns_trace_t g_trace[NS_TRACE_CAP];
static unsigned g_trace_head, g_trace_count, g_trace_left, g_trace_cursor;
static uint32_t g_trace_ms;
static ns_run_mode_t g_previous_mode;

static void ns_record_transition(uint32_t now, const ns_balance_output_t *o) {
    bool change = o->active_mode != g_previous_mode;
    if (o->active_mode != NS_RUN_MODE_PREVIEW) {
        g_trace_left = 0;
        if (g_previous_mode == NS_RUN_MODE_PREVIEW) {
            g_trace_count = g_trace_head = 0;
            g_dump_rem = 0;
        }
    }
    g_previous_mode = o->active_mode;
    if (!change && (o->active_mode == NS_RUN_MODE_PREVIEW || now - g_trace_ms < 10U))
        return;
    g_trace_ms = now;
    ns_trace_t *v = &g_trace[g_trace_head];
    v->ms = now;
    v->mode = (uint16_t)o->active_mode;
    v->lock = (uint16_t)o->lock_reason_mask;
    v->wait = (uint16_t)o->wait_mask;
    v->enabled = o->enabled_mask;
    v->limited = o->torque_limited_mask;
    v->u = (int16_t)(o->leg_u * 1000.0);
    v->mix = (int16_t)(o->motion_mix * 1000.0);
    v->pitch = (int16_t)(o->pitch_deg * 100.0);
    v->rate = (int16_t)(o->pitch_rate_dps * 10.0);
    v->velocity = (int16_t)(o->wheel_vel_mps * 1000.0);
    v->ref = (int16_t)(g_bal_state.vel_ref_mps * 1000.0);
    v->yaw_ref = (int16_t)(g_bal_state.yaw_ref_rads * 1000.0);
    v->trim = (int16_t)(g_bal_state.online_trim_rad * 10000.0);
    for (unsigned i = 0; i < 2; ++i) {
        v->current[i] = (int16_t)(o->wheel_out_amps[i] * 100.0);
        v->actual[i] =
            (int16_t)(g_params.wheel_fb_sign[i] * g_diag.channels[i].last_c620.torque_current_a * 100.0);
    }
    for (unsigned i = 0; i < 4; ++i) {
        v->err[i] = (int16_t)((o->hip_target_sw_deg[i] - o->hip_meas_sw_deg[i]) * 100.0);
        v->tq[i] = (int16_t)(g_diag.channels[NS_CH_J3 + i].last_damiao.torque_nm * 100.0);
    }
    g_trace_head = (g_trace_head + 1U) % NS_TRACE_CAP;
    if (g_trace_count < NS_TRACE_CAP)
        ++g_trace_count;
}

static void ns_trace_value(int32_t x) {
    ns_uart_puts(",");
    ns_uart_put_i32(x);
}

static void ns_dump_trace_row(void) {
    const ns_trace_t *v = &g_trace[g_trace_cursor];
    ns_uart_puts("@E");
    ns_trace_value((int32_t)v->ms);
    ns_trace_value(v->mode);
    ns_trace_value(v->lock);
    ns_trace_value(v->wait);
    ns_trace_value(v->enabled);
    ns_trace_value(v->limited);
    ns_trace_value(v->u);
    ns_trace_value(v->mix);
    ns_trace_value(v->pitch);
    ns_trace_value(v->rate);
    ns_trace_value(v->velocity);
    ns_trace_value(v->ref);
    ns_trace_value(v->yaw_ref);
    ns_trace_value(v->trim);
    for (unsigned i = 0; i < 2; ++i)
        ns_trace_value(v->current[i]);
    for (unsigned i = 0; i < 2; ++i)
        ns_trace_value(v->actual[i]);
    for (unsigned i = 0; i < 4; ++i)
        ns_trace_value(v->err[i]);
    for (unsigned i = 0; i < 4; ++i)
        ns_trace_value(v->tq[i]);
    ns_uart_puts("\r\n");
    g_trace_cursor = (g_trace_cursor + 1U) % NS_TRACE_CAP;
    if (--g_trace_left == 0)
        ns_uart_puts("#TRACE_END\r\n");
}

static void ns_resolve_request(uint32_t now_ms, ns_balance_request_t *req) {
    /* Resolve the operator exactly once per control tick. PA15 and 'x' stay
     * pending between ticks; neither UART nor a cached high RC level can override. */
    bool stop =
        g_stop_pending || (GPIOA_REGS->IDR & (1UL << 15U)) == 0UL ||
        (g_ns_live_ctrl.req_mode == NS_RUN_MODE_PREVIEW && g_bal_state.active_mode != NS_RUN_MODE_PREVIEW);
    g_stop_pending = false;
    ns_balance_remote(&g_rc, now_ms, stop, req);
    if (stop || g_rc.valid)
        g_axis_pending = false;
    if (g_axis_pending) {
        req->requested_mode = NS_RUN_MODE_AXIS_VERIFY;
        req->axis_verify_channel = (ns_channel_id_t)g_ns_live_ctrl.axis_verify_ch;
        req->axis_verify_dir = g_ns_live_ctrl.axis_verify_dir >= 0 ? 1 : -1;
    }
    g_ns_live_ctrl.req_mode = req->requested_mode;
}

static void ns_serial_command(uint8_t ch) {
    if (ch == 'x' || ch == 'X' || ch == '0' || ch == ' ') {
        g_stop_pending = true;
    } else if (!g_rc.valid && !g_axis_pending && ch >= '1' && ch <= '6' &&
               g_bal_state.active_mode == NS_RUN_MODE_PREVIEW && !g_bal_state.axis_done) {
        g_ns_live_ctrl.axis_verify_ch = (uint32_t)(ch - '1');
        g_axis_pending = true;
    } else if (!g_axis_pending && (ch == '+' || ch == '-')) {
        g_ns_live_ctrl.axis_verify_dir = ch == '+' ? 1 : -1;
    } else if (ch == 'h' || ch == 'H' || ch == 'b' || ch == 'B') {
        ns_uart_puts("#RC_REQUIRED\r\n");
    } else if (ch == 'e' || ch == 'E') {
        if (g_bal_state.active_mode == NS_RUN_MODE_PREVIEW && !g_dump_rem && !g_trace_left &&
            g_trace_count) {
            g_trace_left = g_trace_count;
            g_trace_cursor = g_trace_count < NS_TRACE_CAP ? 0U : g_trace_head;
            ns_uart_puts("#TRACE ms,mode,lock,wait,en,lim,u1k,mix1k,p100,dp10,vmm,refmm,yawmrad,trim1e4,"
                         "cmdL100,cmdR100,fbL100,fbR100,err3_100,err4_100,err5_100,err6_100,"
                         "t3_100,t4_100,t5_100,t6_100\r\n");
        }
    } else if (ch == 'z' || ch == 'Z') {
        g_ns_live_ctrl.zero_imu_trim_trigger = 1UL;
    } else if (ch == 'c' || ch == 'C') {
        g_ns_live_ctrl.clear_faults_trigger = 1UL;
    } else if (ch == 'd' || ch == 'D') {
        if (g_bal_log_count > 0U && !g_trace_left && g_dump_rem == 0U) {
            g_dump_rem = g_bal_log_count;
            g_dump_idx = (g_bal_log_count < NS_BAL_LOG_CAP) ? 0U : g_bal_log_head;
            ns_uart_puts("#BAL_LOG_START t_ms,p,dp,v_mms,outL,outR,rpmL,rpmR\r\n");
        } else if (g_bal_log_count == 0U) {
            ns_uart_puts("#BAL_LOG_EMPTY\r\n");
        }
    }
}

static void ns_poll_uart_commands(void) {
    while ((USART1_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t ch = (uint8_t)(USART1_RDR_REG & 0xFFUL);
        ns_serial_command(ch);
    }
}

int main(void) {
    uint32_t last_ctrl_ms = 0UL;
    uint32_t last_log_ms = 0UL;
    uint32_t i;

    ns_board_force_safe_io();
    SYST_CSR_REG = 0UL;
    SYST_RVR_REG = 64000UL - 1UL; /* 1 kHz SysTick from 64 MHz HSI */
    SYST_CVR_REG = 0UL;
    SYST_CSR_REG = 0x07UL;

    ns_usart1_init_115200_rxtx();
    ns_uart7_init_420k_crsf_rx();
    memset(&g_rc, 0, sizeof(g_rc));
    ns_config_init_stage07_baseline(&g_cfg);
    g_cfg.timeliness.passive_listen_stage = false;
    ns_diag_init(&g_diag, &g_cfg);
    ns_balance_params_init_default(&g_params);
    ns_balance_state_init(&g_bal_state);

    /* Populate live-tunable SWD control block */
    memset((void *)&g_ns_live_ctrl, 0, sizeof(g_ns_live_ctrl));
    g_ns_live_ctrl.magic = 0x4354524CUL;
    g_ns_live_ctrl.req_mode = NS_RUN_MODE_PREVIEW;
    g_ns_live_ctrl.axis_verify_dir = +1;
    for (i = 0UL; i < 4UL; ++i)
        g_ns_live_ctrl.stand_target_sw_deg[i] = (float)g_params.hip_stand_target_sw_deg[i];
    g_ns_live_ctrl.hip_kp = (float)g_params.hip_kp;
    g_ns_live_ctrl.hip_kd = (float)g_params.hip_kd;
    g_ns_live_ctrl.lqr_k_theta = (float)g_params.lqr_k_theta_nm_per_rad;
    g_ns_live_ctrl.lqr_k_dtheta = (float)g_params.lqr_k_dtheta_nm_per_rads;
    g_ns_live_ctrl.lqr_k_vel = (float)g_params.lqr_k_vel_nm_per_mps;
    g_ns_live_ctrl.lqr_k_pos = (float)g_params.lqr_k_pos_nm_per_m;
    g_ns_live_ctrl.wheel_max_amps = (float)g_params.wheel_max_current_a;

    (void)ns_mc02_bmi088_init();
    (void)ns_fdcan1_init_normal_1mbps();

    ns_uart_puts("[NS-BAL] stability-r1 PREVIEW CH11 master CH5 wheels\r\n");

    for (;;) {
        uint32_t now_ms = g_ns_systick_ms;
        uint64_t now_us = (uint64_t)now_ms * 1000ULL;

        if ((GPIOA_REGS->IDR & (1UL << 15U)) == 0UL)
            g_stop_pending = true;
        ns_uart_tx_pump();
        ns_uart7_poll_crsf(now_ms);
        ns_poll_uart_commands();
        ns_fdcan1_drain_rx(now_us);

        /* 500 Hz (2 ms) control + active hip feedback loop */
        if ((now_ms - last_ctrl_ms) >= 2UL) {
            ns_balance_request_t req;
            ns_balance_output_t out;
            ns_can_frame_t tx;

            last_ctrl_ms = now_ms;
            (void)ns_mc02_bmi088_poll(now_us, &g_imu);

            /* Sync live-tunable parameters */
            for (i = 0UL; i < 4UL; ++i)
                g_params.hip_stand_target_sw_deg[i] = g_ns_live_ctrl.stand_target_sw_deg[i];
            g_params.hip_kp = g_ns_live_ctrl.hip_kp;
            g_params.hip_kd = g_ns_live_ctrl.hip_kd;
            g_params.lqr_k_theta_nm_per_rad = g_ns_live_ctrl.lqr_k_theta;
            g_params.lqr_k_dtheta_nm_per_rads = g_ns_live_ctrl.lqr_k_dtheta;
            g_params.lqr_k_vel_nm_per_mps = g_ns_live_ctrl.lqr_k_vel;
            g_params.lqr_k_pos_nm_per_m = g_ns_live_ctrl.lqr_k_pos;
            g_params.wheel_max_current_a = g_ns_live_ctrl.wheel_max_amps;

            ns_resolve_request(now_ms, &req);
            if (g_ns_live_ctrl.zero_imu_trim_trigger != 0UL) {
                if (req.reset_fault && g_bal_state.active_mode == NS_RUN_MODE_PREVIEW && g_imu.valid &&
                    g_imu.pitch_rad >= -0.0873 && g_imu.pitch_rad <= 0.0873)
                    g_params.pitch_zero_trim_rad = g_imu.pitch_rad;
                g_ns_live_ctrl.zero_imu_trim_trigger = 0UL;
            }
            static unsigned clear_index;
            if (g_ns_live_ctrl.clear_faults_trigger != 0UL && req.reset_fault &&
                g_bal_state.active_mode == NS_RUN_MODE_PREVIEW &&
                (FDCAN_TXFQS(FDCAN1_BASE_ADDR) & 0x3FU) >= 6U) {
                ns_can_encode_dm_clear_faults((uint16_t)(3U + clear_index), &tx);
                if (ns_fdcan1_tx_frame(&tx) && ++clear_index == 4U) {
                    clear_index = 0;
                    g_ns_live_ctrl.clear_faults_trigger = 0;
                }
            } else if (!req.reset_fault) {
                clear_index = 0;
                g_ns_live_ctrl.clear_faults_trigger = 0;
            }
            ns_balance_step(&g_bal_state, &g_params, &g_cfg, &g_diag, &g_imu, &req, now_us, &out);
            ns_commit_control(&out);
            if (out.active_mode == NS_RUN_MODE_PREVIEW)
                g_axis_pending = false;
            ns_record_transition(now_ms, &out);

            /* Update SWD live telemetry mirror */
            g_ns_live_ctrl.active_mode = (uint32_t)out.active_mode;
            g_ns_live_ctrl.lock_reason_mask = out.lock_reason_mask;
            g_ns_live_ctrl.pitch_deg = (float)out.pitch_deg;
            g_ns_live_ctrl.pitch_rate_dps = (float)out.pitch_rate_dps;
            for (i = 0UL; i < 4UL; ++i) {
                g_ns_live_ctrl.hip_meas_sw_deg[i] = (float)out.hip_meas_sw_deg[i];
                g_ns_live_ctrl.hip_target_sw_deg[i] = (float)out.hip_target_sw_deg[i];
            }
            g_ns_live_ctrl.wheel_preview_amps[0] = (float)out.wheel_preview_amps[0];
            g_ns_live_ctrl.wheel_preview_amps[1] = (float)out.wheel_preview_amps[1];
            g_ns_live_ctrl.wheel_out_amps[0] = (float)out.wheel_out_amps[0];
            g_ns_live_ctrl.wheel_out_amps[1] = (float)out.wheel_out_amps[1];

            /* Record 20 Hz BALANCE flight log into RAM (survives disarm for post-run analysis) */
            if (out.active_mode == NS_RUN_MODE_BALANCE) {
                if (!g_bal_was_active) {
                    g_bal_log_count = 0U;
                    g_bal_log_head = 0U;
                    g_bal_log_last_ms = now_ms;
                    g_bal_was_active = true;
                }
                if ((now_ms - g_bal_log_last_ms) >= 50UL) {
                    ns_bal_log_t *e = &g_bal_log[g_bal_log_head];
                    g_bal_log_last_ms = now_ms;
                    e->t_ms = out.mode_elapsed_ms;
                    e->p_d10 = (int16_t)(out.pitch_deg * 10.0);
                    e->dp_d10 = (int16_t)(out.pitch_rate_dps * 10.0);
                    e->v_mms = (int16_t)(out.wheel_vel_mps * 1000.0);
                    e->out_l_d10 = (int16_t)(out.wheel_out_amps[0] * 10.0);
                    e->out_r_d10 = (int16_t)(out.wheel_out_amps[1] * 10.0);
                    e->rpm_l = g_diag.channels[0].last_c620.rotor_rpm;
                    e->rpm_r = g_diag.channels[1].last_c620.rotor_rpm;
                    g_bal_log_head = (uint16_t)((g_bal_log_head + 1U) % NS_BAL_LOG_CAP);
                    if (g_bal_log_count < NS_BAL_LOG_CAP)
                        ++g_bal_log_count;
                }
            } else {
                g_bal_was_active = false;
            }

            /* Pace non-blocking dump of recorded BALANCE log (1 line per 12 ms when TX buffer has room) */
            if (g_trace_left && (now_ms - last_log_ms) >= 22UL) {
                last_log_ms = now_ms;
                ns_dump_trace_row();
            } else if (g_dump_rem > 0U && ((now_ms - last_log_ms) >= 12UL)) {
                const ns_bal_log_t *e = &g_bal_log[g_dump_idx];
                last_log_ms = now_ms;
                ns_uart_puts("@L,");
                ns_uart_put_i32((int32_t)e->t_ms);
                ns_uart_puts(",");
                ns_uart_put_tenths((double)e->p_d10 * 0.1);
                ns_uart_puts(",");
                ns_uart_put_tenths((double)e->dp_d10 * 0.1);
                ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->v_mms);
                ns_uart_puts(",");
                ns_uart_put_tenths((double)e->out_l_d10 * 0.1);
                ns_uart_puts(",");
                ns_uart_put_tenths((double)e->out_r_d10 * 0.1);
                ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->rpm_l);
                ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->rpm_r);
                ns_uart_puts("\r\n");
                g_dump_idx = (uint16_t)((g_dump_idx + 1U) % NS_BAL_LOG_CAP);
                --g_dump_rem;
                if (g_dump_rem == 0U)
                    ns_uart_puts("#BAL_LOG_END\r\n");
            } else if ((now_ms - last_log_ms) >= 100UL) {
                last_log_ms = now_ms;
                ns_uart_puts("[");
                ns_uart_puts(ns_run_mode_str(out.active_mode));
                ns_uart_puts("] ");
                ns_uart_puts("p=");
                ns_uart_put_tenths(out.pitch_deg);
                ns_uart_puts(" dp=");
                ns_uart_put_tenths(out.pitch_rate_dps);
                ns_uart_puts(" H(tgt/meas/age):");
                for (i = 0UL; i < 4UL; ++i) {
                    uint32_t age =
                        (uint32_t)((now_us - g_diag.channels[NS_CH_J3 + i].last_rx_ts_us) / 1000ULL);
                    ns_uart_puts(" ");
                    ns_uart_put_tenths(out.hip_target_sw_deg[i]);
                    ns_uart_puts("/");
                    ns_uart_put_tenths(out.hip_meas_sw_deg[i]);
                    ns_uart_puts("/");
                    ns_uart_put_i32((int32_t)age);
                }
                ns_uart_puts(" W(preA/outA/rpm):");
                for (i = 0UL; i < 2UL; ++i) {
                    ns_uart_puts(" ");
                    ns_uart_put_tenths(out.wheel_preview_amps[i]);
                    ns_uart_puts("/");
                    ns_uart_put_tenths(out.wheel_out_amps[i]);
                    ns_uart_puts("/");
                    ns_uart_put_i32((int32_t)g_diag.channels[i].last_c620.rotor_rpm);
                }
                ns_uart_puts(" RC(");
                ns_uart_puts((g_rc.valid && (now_ms - g_rc.last_ch_ms) <= 120UL) ? "ok:" : "no:");
                ns_uart_put_i32((int32_t)g_rc.ch[10]);
                ns_uart_puts("/");
                ns_uart_put_i32((int32_t)g_rc.ch[4]);
                ns_uart_puts("/");
                ns_uart_put_i32((int32_t)g_rc.ch[6]);
                ns_uart_puts(") wait=");
                ns_uart_put_i32((int32_t)out.wait_mask);
                ns_uart_puts(" en=");
                ns_uart_put_i32((int32_t)out.enabled_mask);
                ns_uart_puts(" lock=");
                ns_uart_put_i32((int32_t)out.lock_reason_mask);
                ns_uart_puts("\r\n");
            }
        }
    }
}
