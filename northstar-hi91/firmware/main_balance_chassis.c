#include "stm32h723_mc02_regs.h"
#include "mc02_hi91_rx.h"

#include "northstar/ns_balance.h"
#include "northstar/ns_can_tx.h"
#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"

#include <string.h>

/*
 * Loaded low-height start, MC02. Only the RC receiver can request motion.
 * CH11 low disarms. CH5 must be low through hold readiness before balance.
 * UART permits stop and log export, never an independent arm request.
 */

#define NS_RXF0_ELEMENTS       64UL
#define NS_RXF0_WORDS_PER_EL    4UL
#define NS_TXBUF_OFFSET_WORDS 256UL /* 0x400 byte offset in SRAMCAN */
#define NS_TXBUF_COUNT          8UL
#define NS_TXBUF_WORDS_PER_EL   4UL

#define USART_CR1_RE           (1UL << 2)
#define USART_CR1_FIFOEN       (1UL << 29)
#define USART_ISR_RXNE         (1UL << 5)
#define USART1_RDR_REG         NS_REG32(USART1_BASE_ADDR + 0x24UL)

/* UART7 (0x40007800) - PE7 RX (AF7), 420000 8N1 ELRS CRSF receiver */
#define RCC_AHB4ENR_GPIOEEN    (1UL << 4)
#define RCC_APB1LENR_REG       NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_UART7EN   (1UL << 30)
#define GPIOE_REGS             ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define UART7_BASE_ADDR        0x40007800UL
#define UART7_CR1_REG          NS_REG32(UART7_BASE_ADDR + 0x00UL)
#define UART7_BRR_REG          NS_REG32(UART7_BASE_ADDR + 0x0CUL)
#define UART7_ISR_REG          NS_REG32(UART7_BASE_ADDR + 0x1CUL)
#define UART7_ICR_REG          NS_REG32(UART7_BASE_ADDR + 0x20UL)
#define UART7_RDR_REG          NS_REG32(UART7_BASE_ADDR + 0x24UL)

extern bool ns_mc02_bmi088_init(void);
extern void ns_mc02_bmi088_set_axis(uint8_t pitch_gyro_axis, int8_t pitch_sign);
extern bool ns_mc02_bmi088_poll(uint64_t now_us, ns_imu_sample_t *out);

__attribute__((section(".ns_swd_mailbox"), used))
volatile ns_swd_mailbox_t g_ns_swd_mailbox;

volatile uint32_t g_ns_systick_ms = 0UL;

/* Live SWD-writable control/tuning struct (inspectable/writable over Horco SWD without reflashing) */
typedef struct {
    uint32_t magic;                /* 0x4354524C "CTRL" */
    uint32_t req_mode;             /* 0=PREVIEW, 1=AXIS_VERIFY, 2=HIP_HOLD, 3=BALANCE */
    uint32_t axis_verify_ch;       /* 0..5 */
    int32_t  axis_verify_dir;      /* +1 or -1 */
    uint32_t clear_faults_trigger; /* Write 1 to pulse 0xFB on J3..J6 in PREVIEW */
    uint32_t zero_imu_trim_trigger;/* Write 1 to capture pitch_zero_trim_rad in PREVIEW */
    float    stand_target_sw_deg[4];
    float    hip_kp;
    float    hip_kd;
    float    lqr_k_theta;
    float    lqr_k_dtheta;
    float    lqr_k_vel;
    float    lqr_k_pos;
    float    wheel_max_amps;
    /* Live telemetry mirror for SWD scripts */
    uint32_t active_mode;
    uint32_t lock_reason_mask;
    float    pitch_deg;
    float    pitch_rate_dps;
    float    hip_meas_sw_deg[4];
    float    hip_target_sw_deg[4];
    float    wheel_preview_amps[2];
    float    wheel_out_amps[2];
} ns_live_ctrl_t;

volatile ns_live_ctrl_t g_ns_live_ctrl;

static ns_vehicle_config_t g_cfg;
static ns_diag_context_t   g_diag;
static ns_balance_params_t g_params;
static ns_balance_state_t  g_bal_state;
static ns_imu_sample_t     g_imu;
static bool                g_hip_enabled_sent[4];

/* ELRS CRSF receiver state on UART7 (PE7 RX, 420000 8N1) */
typedef struct {
    uint8_t  buf[64];
    uint8_t  idx;
    uint32_t last_byte_ms;
    uint32_t last_ch_ms;
    uint16_t ch[16];
    uint32_t last_link_ms;
    bool     link_seen;
    uint8_t  lq;
    bool     valid;
    bool     arm_low_seen;
    bool     wheel_low_seen;
} ns_crsf_rx_t;

static ns_crsf_rx_t g_rc;
static bool g_stop_requested;

/* On-board 200-frame (10 s @ 20 Hz) BALANCE flight recorder (survives disarm; send 'd' on COM22 to dump) */
typedef struct {
    uint32_t t_ms;
    int16_t  p_d10;
    int16_t  dp_d10;
    int16_t  v_mms;
    int16_t  out_l_d10;
    int16_t  out_r_d10;
    int16_t  rpm_l;
    int16_t  rpm_r;
} ns_bal_log_t;

#define NS_BAL_LOG_CAP 200U
static ns_bal_log_t g_bal_log[NS_BAL_LOG_CAP];
static uint16_t     g_bal_log_count = 0U;
static uint16_t     g_bal_log_head = 0U;
static uint32_t     g_bal_log_last_ms = 0U;
static bool         g_bal_was_active = false;
static uint16_t     g_dump_rem = 0U;
static uint16_t     g_dump_idx = 0U;

void SysTick_Handler(void) {
    g_ns_systick_ms += 1UL;
}

void ns_board_force_safe_io(void) {
    uint32_t moder;
    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN |
                        RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOHEN);
    (void)RCC_AHB4ENR_REG;

    /* PC13=0 (OUT2 off), PC14=0 (OUT1 off), PC15=1 (5V peripheral rail on) */
    GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U)) | (1UL << 15U);
    moder = GPIOC_REGS->MODER;
    moder &= ~((3UL << 26U) | (3UL << 28U) | (3UL << 30U));
    moder |=  ((1UL << 26U) | (1UL << 28U) | (1UL << 30U));
    GPIOC_REGS->MODER = moder;

    /* PA15 USER_KEY input with pull-up (active low -> instant disarm) */
    GPIOA_REGS->MODER &= ~(3UL << 30U);
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~(3UL << 30U)) | (1UL << 30U);
}

static bool ns_fdcan1_init_normal_1mbps(void) {
    uint32_t timeout, i;
    volatile uint32_t *msg_ram = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;

    /* PD0 (CAN1_RX) & PD1 (CAN1_TX) -> AF9, Pull-Up */
    GPIOD_REGS->AFRL  = (GPIOD_REGS->AFRL  & ~0xFFUL) | 0x99UL;
    GPIOD_REGS->PUPDR = (GPIOD_REGS->PUPDR & ~0x0FUL) | 0x05UL;
    GPIOD_REGS->MODER = (GPIOD_REGS->MODER & ~0x0FUL) | 0x0AUL;

    RCC_CR_REG |= RCC_CR_HSEON;
    timeout = 2000000UL;
    while (((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) && (timeout > 0UL)) --timeout;
    if ((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) return false;

    RCC_D2CCIP1R_REG &= ~(3UL << 28U); /* HSE 24 MHz */
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;

    FDCAN_CCCR(FDCAN2_BASE_ADDR) |= FDCAN_CCCR_INIT;
    FDCAN_CCCR(FDCAN3_BASE_ADDR) |= FDCAN_CCCR_INIT;

    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_INIT;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) && (timeout > 0UL)) --timeout;
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_CCE;

    for (i = 0UL; i < (SRAMCAN_SIZE_BYTES / 4UL); ++i) msg_ram[i] = 0UL;

    /* 24 MHz / 24 tq = 1,000,000 bps (Classic Standard CAN) */
    FDCAN_NBTP(FDCAN1_BASE_ADDR)  = (3UL << 25U) | (0UL << 16U) | (18UL << 8U) | 3UL;
    FDCAN_GFC(FDCAN1_BASE_ADDR)   = 0x00000000UL;
    FDCAN_SIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_XIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_RXESC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_TXESC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_RXF0C(FDCAN1_BASE_ADDR) = (NS_RXF0_ELEMENTS << 16U) | 0UL;
    /* Dedicated TX FIFO of 8 classic 8-byte elements at word offset 256 (byte offset 0x400) */
    FDCAN_TXBC(FDCAN1_BASE_ADDR)  = (NS_TXBUF_COUNT << 24U) | (NS_TXBUF_OFFSET_WORDS << 2U);

    FDCAN_CCCR(FDCAN1_BASE_ADDR) = 0x00000000UL; /* Normal Classic CAN, INIT=0 */
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) && (timeout > 0UL)) --timeout;
    return ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL);
}

static bool ns_fdcan1_tx_frame(const ns_can_frame_t *f) {
    uint32_t txfqs = FDCAN_TXFQS(FDCAN1_BASE_ADDR);
    uint32_t put_idx;
    volatile uint32_t *el;
    uint32_t w2, w3;

    if ((txfqs & (1UL << 21U)) != 0UL) { /* TFQF full */
        return false;
    }
    put_idx = (txfqs >> 16U) & 0x1FUL;
    el = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR +
         NS_TXBUF_OFFSET_WORDS + (put_idx * NS_TXBUF_WORDS_PER_EL);

    w2 = ((uint32_t)f->data[0]) | ((uint32_t)f->data[1] << 8U) |
         ((uint32_t)f->data[2] << 16U) | ((uint32_t)f->data[3] << 24U);
    w3 = ((uint32_t)f->data[4]) | ((uint32_t)f->data[5] << 8U) |
         ((uint32_t)f->data[6] << 16U) | ((uint32_t)f->data[7] << 24U);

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
        if ((rxf0s & 0x7FUL) == 0UL) break;
        get_idx = (rxf0s >> 8U) & 0x3FUL;
        el = fifo + (get_idx * NS_RXF0_WORDS_PER_EL);
        r0 = el[0]; r1 = el[1]; w2 = el[2]; w3 = el[3];
        FDCAN_RXF0A(FDCAN1_BASE_ADDR) = get_idx;

        memset(&f, 0, sizeof(f));
        f.timestamp_us = now_us;
        f.is_extended = ((r0 & (1UL << 30U)) != 0UL);
        f.is_rtr = ((r0 & (1UL << 29U)) != 0UL);
        f.can_id = f.is_extended ? (r0 & 0x1FFFFFFFUL) : ((r0 >> 18U) & 0x7FFUL);
        f.is_fd = ((r1 & (1UL << 21U)) != 0UL);
        f.dlc = (uint8_t)((r1 >> 16U) & 0x0FUL);
        f.data[0] = (uint8_t)(w2 & 0xFFUL); f.data[1] = (uint8_t)((w2 >> 8U) & 0xFFUL);
        f.data[2] = (uint8_t)((w2 >> 16U) & 0xFFUL); f.data[3] = (uint8_t)((w2 >> 24U) & 0xFFUL);
        f.data[4] = (uint8_t)(w3 & 0xFFUL); f.data[5] = (uint8_t)((w3 >> 8U) & 0xFFUL);
        f.data[6] = (uint8_t)((w3 >> 16U) & 0xFFUL); f.data[7] = (uint8_t)((w3 >> 24U) & 0xFFUL);
        (void)ns_diag_ingest_frame(&g_diag, &g_cfg, &f, NULL);
    }
}

static void ns_usart1_init_115200_rxtx(void) {
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~(7UL << 3U)) | (3UL << 3U);
    RCC_APB2ENR_REG |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR_REG;
    /* PA9=TX (AF7), PA10=RX (AF7) */
    GPIOA_REGS->AFRH  = (GPIOA_REGS->AFRH  & ~((0xFUL << 4U) | (0xFUL << 8U))) | ((7UL << 4U) | (7UL << 8U));
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~((3UL << 18U) | (3UL << 20U))) | ((1UL << 18U) | (1UL << 20U));
    GPIOA_REGS->MODER = (GPIOA_REGS->MODER & ~((3UL << 18U) | (3UL << 20U))) | ((2UL << 18U) | (2UL << 20U));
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
    GPIOE_REGS->AFRL  = (GPIOE_REGS->AFRL  & ~(0xFUL << 28U)) | (7UL << 28U);
    GPIOE_REGS->PUPDR = (GPIOE_REGS->PUPDR & ~(3UL << 14U))   | (1UL << 14U);
    GPIOE_REGS->MODER = (GPIOE_REGS->MODER & ~(3UL << 14U))   | (2UL << 14U);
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
        if (g_rc.idx > 0U && (now_ms - g_rc.last_byte_ms) > 3UL) {
            g_rc.idx = 0U;
        }
        g_rc.last_byte_ms = now_ms;
        if (g_rc.idx == 0U && byte != 0xC8U) {
            continue;
        }
        if (g_rc.idx < sizeof(g_rc.buf)) {
            g_rc.buf[g_rc.idx++] = byte;
        } else {
            g_rc.idx = 0U;
            continue;
        }
        if (g_rc.idx < 2U) {
            continue;
        }
        uint8_t flen = g_rc.buf[1];
        if (flen < 2U || flen > 62U) {
            g_rc.idx = 0U;
            continue;
        }
        if (g_rc.idx < (uint8_t)(flen + 2U)) {
            continue;
        }
        g_rc.idx = 0U;
        if (ns_crsf_crc8(&g_rc.buf[2], (uint8_t)(flen - 1U)) != g_rc.buf[flen + 1U]) {
            continue;
        }
        if (g_rc.buf[2] == 0x14U && flen == 12U) {
            g_rc.lq = g_rc.buf[5];
            g_rc.last_link_ms = now_ms;
            g_rc.link_seen = true;
        } else if (g_rc.buf[2] == 0x16U && flen == 24U) {
            uint8_t i;
            for (i = 0U; i < 16U; ++i) {
                uint32_t bitpos = (uint32_t)i * 11UL;
                uint32_t bytepos = 3UL + (bitpos >> 3U);
                uint32_t shift = bitpos & 7UL;
                uint32_t bits = (uint32_t)g_rc.buf[bytepos] |
                                ((uint32_t)g_rc.buf[bytepos + 1U] << 8U);
                if (shift > 5UL) {
                    bits |= ((uint32_t)g_rc.buf[bytepos + 2U] << 16U);
                }
                g_rc.ch[i] = (uint16_t)((bits >> shift) & 0x7FFUL);
            }
            g_rc.last_ch_ms = now_ms;
            g_rc.valid = true;
        }
    }
}

static bool ns_rc_fresh(uint32_t now_ms) {
    return g_rc.valid && (now_ms - g_rc.last_ch_ms) <= 120UL &&
        (!g_rc.link_seen || (g_rc.lq > 0U && (now_ms - g_rc.last_link_ms) <= 1200UL));
}

static void ns_apply_rc_switches(uint32_t now_ms) {
    bool rc_fresh = ns_rc_fresh(now_ms);
    if (!rc_fresh || g_stop_requested) {
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_PREVIEW;
        g_rc.arm_low_seen = false;
        g_rc.wheel_low_seen = false;
        if (rc_fresh && g_rc.ch[10] >= 172U && g_rc.ch[10] <= 430U)
            g_stop_requested = false;
        return;
    }
    uint16_t ch11 = g_rc.ch[10]; /* CH11: Master Arm + Hip Hold */
    uint16_t ch5  = g_rc.ch[4];  /* CH5:  Wheel Balance Engage (moved from CH12) */

    if (ch11 >= 172U && ch11 <= 430U) {
        g_rc.arm_low_seen = true;
        g_rc.wheel_low_seen = false;
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_PREVIEW;
        return;
    }
    if (!g_rc.arm_low_seen || ch11 < 1500U || ch11 > 1811U) {
        g_rc.wheel_low_seen = false;
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_PREVIEW;
        return;
    }
    /* CH11 is armed high: check CH5 for HIP_HOLD vs BALANCE */
    if (ch5 >= 172U && ch5 <= 1200U) {
        g_rc.wheel_low_seen = true;
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_HIP_HOLD;
    } else if (g_rc.wheel_low_seen && ch5 >= 1550U && ch5 <= 1811U &&
               g_bal_state.active_mode != NS_RUN_MODE_PREVIEW) {
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_BALANCE;
    } else {
        /* CH5 was already high before arming -> stay safely in HIP_HOLD */
        g_ns_live_ctrl.req_mode = NS_RUN_MODE_HIP_HOLD;
    }
}

/* Non-blocking USART1 TX ring buffer so 115200 logging NEVER stalls the 500 Hz control loop! */
enum { NS_LOG_RING_MASK = 1023U };
static char     g_tx_ring[NS_LOG_RING_MASK + 1U];
static uint16_t g_tx_head = 0U;
static uint16_t g_tx_tail = 0U;

static void ns_uart_tx_pump(void) {
    while (g_tx_tail != g_tx_head && ((USART1_ISR_REG & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART1_TDR_REG = (uint8_t)g_tx_ring[g_tx_tail];
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & NS_LOG_RING_MASK);
    }
}

static void ns_uart_puts(const char *s) {
    while (*s != '\0') {
        uint16_t next = (uint16_t)((g_tx_head + 1U) & NS_LOG_RING_MASK);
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
        char c[2] = { buf[--i], '\0' };
        ns_uart_puts(c);
    }
}

/* J3..J6 in CAN order. Preserve raw 12-bit V/T for range verification,
 * plus MOS/rotor temperatures. Keep @H, @S, @V and dump formats intact.
 * Skip the entire optional row if the nonblocking queue is nearly full. */
static void ns_log_joints(uint32_t elapsed_ms) {
    if (((g_tx_tail - g_tx_head - 1U) & NS_LOG_RING_MASK) < 144U) return;
    ns_uart_puts("@J,"); ns_uart_put_i32((int32_t)elapsed_ms);
    ns_uart_puts(","); ns_uart_put_i32((int32_t)(g_bal_state.leg_u_filt * 10000.0));
    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.leg_rate_e5);
    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.rear_release_ms);
    for (int i = 0; i < 4; ++i) {
        const ns_damiao_feedback_t *fb = &g_diag.channels[NS_CH_J3+i].last_damiao;
        ns_uart_puts(","); ns_uart_put_i32(fb->velocity_raw);
        ns_uart_puts(","); ns_uart_put_i32(fb->torque_raw);
        ns_uart_puts(","); ns_uart_put_i32(fb->mos_temp_c);
        ns_uart_puts(","); ns_uart_put_i32(fb->rotor_temp_c);
    }
    ns_uart_puts("\r\n");
}

static int32_t scaled(double value, double scale) {
    /* Also exclude NaN and infinities before converting to integer. */
    double n = value * scale;
    if (!(n >= -2147483647.0 && n <= 2147483646.0)) return INT32_MIN;
    return (int32_t)(n + (n >= 0.0 ? 0.5 : -0.5));
}

/* A single optional row from the same control tick as @S/@J.
 * Keep the two time bases separate. No path back to the controller. */
static void ns_log_imus(uint32_t ms, const ns_balance_output_t *out, uint32_t late) {
    const ns_hi91_t *x = mc02_hi91_latest();
    if (((g_tx_tail - g_tx_head - 1U) & NS_LOG_RING_MASK) < 384U) return;
    const double pitch = g_imu.pitch_rad * NS_RAD_TO_DEG;
    const int32_t values[] = {
        (int32_t)ms, (int32_t)out->mode_elapsed_ms,
        g_imu.valid && (ms - (uint32_t)(g_imu.timestamp_us / 1000ULL)) <= 4U,
        scaled(pitch, 1000), scaled(g_imu.pitch_rate_rad_s * NS_RAD_TO_DEG, 100),
        scaled(g_imu.roll_rad * NS_RAD_TO_DEG, 1000),
        scaled(pitch - out->pitch_deg, 1000),
        ns_hi91_fresh(x, ms), (int32_t)x->frames, (int32_t)x->rx_ms,
        (int32_t)x->sensor_ms, x->status,
        scaled(x->rpy_deg[0], 1000), scaled(x->rpy_deg[1], 1000),
        scaled(x->rpy_deg[2], 1000),
        scaled(x->gyro_dps[0], 100), scaled(x->gyro_dps[1], 100),
        scaled(x->gyro_dps[2], 100),
        scaled(x->accel_g[0], 1000), scaled(x->accel_g[1], 1000),
        scaled(x->accel_g[2], 1000),
        (int32_t)x->crc_errors, (int32_t)x->rejected, (int32_t)mc02_hi91_errors(),
        (int32_t)mc02_hi91_bytes(), (int32_t)late,
    };
    _Static_assert(sizeof(values) / sizeof(values[0]) * 12 + 4 <= 384, "IMU log budget");
    ns_uart_puts("@I");
    for (unsigned j = 0; j < sizeof(values) / sizeof(values[0]); ++j) {
        ns_uart_puts(",");
        ns_uart_put_i32(values[j]);
    }
    ns_uart_puts("\r\n");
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

static void ns_poll_uart_commands(void) {
    while ((USART1_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t ch = (uint8_t)(USART1_RDR_REG & 0xFFUL);
        if (ch == 'x' || ch == 'X' || ch == '0' || ch == ' ') {
            g_stop_requested = true;
        } else if (ch == 'd' || ch == 'D') {
            if (g_bal_log_count > 0U && g_dump_rem == 0U) {
                g_dump_rem = g_bal_log_count;
                g_dump_idx = (g_bal_log_count < NS_BAL_LOG_CAP) ? 0U : g_bal_log_head;
                ns_uart_puts("#BAL_LOG_START t_ms,p,dp,v_mms,outL,outR,rpmL,rpmR\r\n");
            } else if (g_bal_log_count == 0U) {
                ns_uart_puts("#BAL_LOG_EMPTY\r\n");
            }
        }
    }
}

int main(void) {
    uint32_t late_ticks = 0;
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
    for (i = 0UL; i < 4UL; ++i) g_ns_live_ctrl.stand_target_sw_deg[i] = (float)g_params.hip_stand_target_sw_deg[i];
    g_ns_live_ctrl.hip_kp = (float)g_params.hip_kp;
    g_ns_live_ctrl.hip_kd = (float)g_params.hip_kd;
    g_ns_live_ctrl.lqr_k_theta = (float)g_params.lqr_k_theta_nm_per_rad;
    g_ns_live_ctrl.lqr_k_dtheta = (float)g_params.lqr_k_dtheta_nm_per_rads;
    g_ns_live_ctrl.lqr_k_vel = (float)g_params.lqr_k_vel_nm_per_mps;
    g_ns_live_ctrl.lqr_k_pos = (float)g_params.lqr_k_pos_nm_per_m;
    g_ns_live_ctrl.wheel_max_amps = (float)g_params.wheel_max_current_a;

    (void)ns_mc02_bmi088_init();
    (void)ns_fdcan1_init_normal_1mbps();

    mc02_hi91_init();
    ns_uart_puts("[NS-BAL] LOW-START-R1 HI91-RX PREVIEW (disarmed)\r\n");

    for (;;) {
        mc02_hi91_poll();
        uint32_t now_ms = g_ns_systick_ms;
        uint64_t now_us = (uint64_t)now_ms * 1000ULL;

        /* Hardware USER_KEY (PA15 active low) instant disarm */
        if ((GPIOA_REGS->IDR & (1UL << 15U)) == 0UL) {
            g_stop_requested = true;
        }
        ns_uart_tx_pump();
        ns_uart7_poll_crsf(now_ms);
        ns_poll_uart_commands();
        ns_apply_rc_switches(now_ms);
        ns_fdcan1_drain_rx(now_us);

        /* 500 Hz (2 ms) control + active hip feedback loop */
        if ((now_ms - last_ctrl_ms) >= 2UL) {
            ns_balance_request_t req;
            ns_balance_output_t out;
            ns_can_frame_t tx;

            if (last_ctrl_ms != 0 && now_ms - last_ctrl_ms > 2U) ++late_ticks;
            last_ctrl_ms = now_ms;
            (void)ns_mc02_bmi088_poll(now_us, &g_imu);

            /* Sync live-tunable parameters */
            for (i = 0UL; i < 4UL; ++i) g_params.hip_stand_target_sw_deg[i] = g_ns_live_ctrl.stand_target_sw_deg[i];
            g_params.hip_kp = g_ns_live_ctrl.hip_kp;
            g_params.hip_kd = g_ns_live_ctrl.hip_kd;
            g_params.lqr_k_theta_nm_per_rad = g_ns_live_ctrl.lqr_k_theta;
            g_params.lqr_k_dtheta_nm_per_rads = g_ns_live_ctrl.lqr_k_dtheta;
            g_params.lqr_k_vel_nm_per_mps = g_ns_live_ctrl.lqr_k_vel;
            g_params.lqr_k_pos_nm_per_m = g_ns_live_ctrl.lqr_k_pos;
            g_params.wheel_max_current_a = g_ns_live_ctrl.wheel_max_amps;

            if (g_ns_live_ctrl.zero_imu_trim_trigger != 0UL &&
                g_bal_state.active_mode == NS_RUN_MODE_PREVIEW && g_imu.valid) {
                g_params.pitch_zero_trim_rad = g_imu.pitch_rad;
                /* Manual 'z' captures the complete target for this boot. */
                g_params.use_payload_trim = false;
                g_ns_live_ctrl.zero_imu_trim_trigger = 0UL;
            }
            if (g_ns_live_ctrl.clear_faults_trigger != 0UL &&
                g_bal_state.active_mode == NS_RUN_MODE_PREVIEW) {
                for (i = 0UL; i < 4UL; ++i) {
                    ns_can_encode_dm_clear_faults((uint16_t)(3U + i), &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                }
                g_ns_live_ctrl.clear_faults_trigger = 0UL;
            }

            req.requested_mode = (ns_run_mode_t)g_ns_live_ctrl.req_mode;
            req.ch5_raw = 0U;
            req.axis_verify_channel = (ns_channel_id_t)g_ns_live_ctrl.axis_verify_ch;
            req.axis_verify_dir = (g_ns_live_ctrl.axis_verify_dir >= 0) ? +1 : -1;
            req.cmd_vel_mps = 0.0;
            req.cmd_yaw_rads = 0.0;
            req.cmd_leg_u = 0.0;
            if (ns_rc_fresh(now_ms)) {
                /* CH2 forward/back, CH1 turn. The controller applies its own height cap. */
                double drive = ((double)((int32_t)g_rc.ch[1] - 992)) / 820.0;
                double turn  = ((double)((int32_t)g_rc.ch[0] - 992)) / 820.0;
                /* CH7 knob (ch[6]): 1811 low, 172 high. This is a pose command. */
                double leg_u = ((double)(1811 - (int32_t)g_rc.ch[6])) / (1811.0 - 172.0);
                if (drive > -0.06 && drive < 0.06) drive = 0.0;
                if (turn  > -0.06 && turn  < 0.06) turn  = 0.0;
                if (drive >  1.0) drive =  1.0;
                if (drive < -1.0) drive = -1.0;
                if (turn  >  1.0) turn  =  1.0;
                if (turn  < -1.0) turn  = -1.0;
                if (leg_u <  0.0) leg_u =  0.0;
                if (leg_u >  1.0) leg_u =  1.0;
                req.cmd_vel_mps  =  drive * 1.50;
                req.cmd_yaw_rads = -turn  * 2.40;
                req.cmd_leg_u    =  leg_u;
                req.ch5_raw      = g_rc.ch[4];
            }

            ns_balance_step(&g_bal_state, &g_params, &g_cfg, &g_diag, &g_imu, &req, now_us, &out);

            /* Transmit 4 hip frames: 0xFD passive poll in PREVIEW (fresh feedback!), 0xFC/MIT when active */
            for (i = 0UL; i < 4UL; ++i) {
                uint16_t esc_id = (uint16_t)(3U + i);
                if (!out.hip_should_enable[i]) {
                    g_hip_enabled_sent[i] = false;
                    ns_can_encode_dm_disable(esc_id, &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                } else if (!g_hip_enabled_sent[i]) {
                    ns_can_encode_dm_enable(esc_id, &tx);
                    g_hip_enabled_sent[i] = ns_fdcan1_tx_frame(&tx);
                } else {
                    ns_can_encode_dm_mit(esc_id,
                                         out.hip_preview_raw_pos_rad[i],
                                         0.0,
                                         out.hip_cmd_kp[i],
                                         out.hip_cmd_kd[i],
                                         out.hip_cmd_tff_nm[i],
                                         12.5, 45.0, 54.0,
                                         &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                }
            }

            /* Transmit C620 wheel current frame 0x200 (0,0 in PREVIEW and HIP_HOLD) */
            ns_can_encode_c620_0x200(out.wheel_c620_raw_cmd[0], out.wheel_c620_raw_cmd[1], 0, 0, &tx);
            (void)ns_fdcan1_tx_frame(&tx);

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
                    if (g_bal_log_count < NS_BAL_LOG_CAP) ++g_bal_log_count;
                }
            } else {
                g_bal_was_active = false;
            }

            /* Pace non-blocking dump of recorded BALANCE log (1 line per 12 ms when TX buffer has room) */
            if (g_dump_rem > 0U && ((now_ms - last_log_ms) >= 12UL)) {
                const ns_bal_log_t *e = &g_bal_log[g_dump_idx];
                last_log_ms = now_ms;
                ns_uart_puts("@L,");
                ns_uart_put_i32((int32_t)e->t_ms); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->p_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->dp_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->v_mms); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->out_l_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->out_r_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->rpm_l); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->rpm_r); ns_uart_puts("\r\n");
                g_dump_idx = (uint16_t)((g_dump_idx + 1U) % NS_BAL_LOG_CAP);
                --g_dump_rem;
                if (g_dump_rem == 0U) ns_uart_puts("#BAL_LOG_END\r\n");
            } else if ((now_ms - last_log_ms) >= 100UL) {
                last_log_ms = now_ms;
                ns_uart_puts("["); ns_uart_puts(ns_run_mode_str(out.active_mode)); ns_uart_puts("] ");
                ns_uart_puts("p="); ns_uart_put_tenths(out.pitch_deg);
                ns_uart_puts(" dp="); ns_uart_put_tenths(out.pitch_rate_dps);
                ns_uart_puts(" H(tgt/meas/age):");
                for (i = 0UL; i < 4UL; ++i) {
                    uint32_t age = (uint32_t)((now_us - g_diag.channels[NS_CH_J3 + i].last_rx_ts_us) / 1000ULL);
                    ns_uart_puts(" "); ns_uart_put_tenths(out.hip_target_sw_deg[i]);
                    ns_uart_puts("/"); ns_uart_put_tenths(out.hip_meas_sw_deg[i]);
                    ns_uart_puts("/"); ns_uart_put_i32((int32_t)age);
                }
                ns_uart_puts(" W(preA/outA/rpm):");
                for (i = 0UL; i < 2UL; ++i) {
                    ns_uart_puts(" "); ns_uart_put_tenths(out.wheel_preview_amps[i]);
                    ns_uart_puts("/"); ns_uart_put_tenths(out.wheel_out_amps[i]);
                    ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_diag.channels[i].last_c620.rotor_rpm);
                }
                ns_uart_puts(" RC(");
                ns_uart_puts(ns_rc_fresh(now_ms) ? "ok:" : "no:");
                ns_uart_put_i32((int32_t)g_rc.ch[10]);
                ns_uart_puts("/");
                ns_uart_put_i32((int32_t)g_rc.ch[4]);
                ns_uart_puts("/");
                ns_uart_put_i32((int32_t)g_rc.ch[6]);
                ns_uart_puts(") lock="); ns_uart_put_i32((int32_t)out.lock_reason_mask);
                ns_uart_puts("\r\n");
                if (out.active_mode == NS_RUN_MODE_HIP_HOLD) {
                    /* Entry tilt/roll, rear stage, both-direction readiness (ms). */
                    ns_uart_puts("@H,");
                    ns_uart_put_tenths((g_imu.pitch_rad - g_params.pitch_zero_trim_rad) * NS_RAD_TO_DEG);
                    ns_uart_puts(","); ns_uart_put_tenths(g_imu.roll_rad * NS_RAD_TO_DEG);
                    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.rear_low_start);
                    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.rear_ready_ms);
                    ns_uart_puts("\r\n");
                }
                /* Same control tick as the line above. Keep the preview
                 * and black-box formats intact. Motor feedback is raw,
                 * before the left-wheel sign correction. */
                if (out.active_mode == NS_RUN_MODE_BALANCE) {
                    ns_uart_puts("@S,"); ns_uart_put_i32((int32_t)out.mode_elapsed_ms);
                    ns_uart_puts(","); ns_uart_put_i32(g_rc.ch[0]);
                    ns_uart_puts(","); ns_uart_put_i32(g_rc.ch[1]);
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)(out.wheel_pos_m * 1000.0));
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)(out.wheel_vel_mps * 1000.0));
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)(g_imu.yaw_rate_rad_s * 1000.0));
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)(g_bal_state.online_trim_rad * 1000000.0));
                    ns_uart_puts(","); ns_uart_put_i32(g_diag.channels[NS_CH_W1].last_c620.raw_current);
                    ns_uart_puts(","); ns_uart_put_i32(g_diag.channels[NS_CH_W2].last_c620.raw_current);
                    ns_uart_puts("\r\n");
                    /* Speed reference (mm/s), stop window (ms), common assist (mNm). */
                    ns_uart_puts("@V,"); ns_uart_put_i32((int32_t)out.mode_elapsed_ms);
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)(g_bal_state.vel_ref_mps * 1000.0));
                    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.stop_left_ms);
                    ns_uart_puts(","); ns_uart_put_i32(out.hold_assist_mnm);
                    ns_uart_puts("\r\n");
                }
                if (out.active_mode == NS_RUN_MODE_BALANCE || out.active_mode == NS_RUN_MODE_HIP_HOLD) {
                    ns_log_joints(out.mode_elapsed_ms);
                    /* Mask 15 means all four report ENABLED. The ready counter
                     * is separate, since position tracking still matters. */
                    unsigned enabled = 0U;
                    for (i=0U; i<4U; ++i) {
                        if (g_diag.channels[NS_CH_J3+i].last_damiao.state_code == NS_DM_STATE_ENABLED)
                            enabled |= (1U << i);
                    }
                    ns_uart_puts("@R,"); ns_uart_put_i32((int32_t)enabled);
                    ns_uart_puts(","); ns_uart_put_i32((int32_t)g_bal_state.monitor_launch);
                    ns_uart_puts(","); ns_uart_put_i32(g_bal_state.start_stall_ms);
                    ns_uart_puts("\r\n");
                }
                ns_log_imus(now_ms, &out, late_ticks);
            }
        }
    }
}
