#include "stm32h723_mc02_regs.h"

#include "northstar/ns_can_tx.h"
#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"
#include "northstar/ns_vmc_lqr.h"
#include "mc02_hi91_rx.h"

#include <string.h>

/*
 * Northstar Stage-1 VMC + 6-State Coupled LQR Firmware (DM-MC02-H7 / STM32H723VGT6)
 *
 * Key upgrades over 4-state chassis firmware:
 *   1. Exact coaxial VMC kinematics & Jacobian J^T per leg (L0, theta0, F_N support est)
 *   2. Coupled 2x6 LQR [theta, dtheta, x, dx, phi, dphi]^T -> [Tw, Tp]^T with K(L0) fit
 *   3. Hip-assisted STAND_UP with positive rear pre-sweep (+6 deg) & <=0.45 m/s wheel guard
 *   4. Bilateral anti-split PD + Roll leveling force distribution + 2-state velocity KF
 *   5. STM32H7 Hardware Independent Watchdog (IWDG1, ~100 ms timeout) + CRSF LQ check
 */

#define NS_RXF0_ELEMENTS       64UL
#define NS_RXF0_WORDS_PER_EL    4UL
#define NS_TXBUF_OFFSET_WORDS 256UL
#define NS_TXBUF_COUNT          8UL
#define NS_TXBUF_WORDS_PER_EL   4UL

#define USART_CR1_RE           (1UL << 2)
#define USART_CR1_RXNEIE       (1UL << 5)
#define USART_CR1_FIFOEN       (1UL << 29)
#define USART_ISR_RXNE         (1UL << 5)
#define NVIC_ISER2_REG         NS_REG32(0xE000E108UL) /* IRQs 64..95; UART7=82 -> bit 18 */
#define USART1_RDR_REG         NS_REG32(USART1_BASE_ADDR + 0x24UL)

/* UART7 (PE7 AF7, 420000 8N1 ELRS CRSF RX) */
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

/* STM32H723 IWDG1 (0x58004800) - ~100 ms hardware watchdog on LSI 32 kHz */
#define IWDG1_BASE_ADDR        0x58004800UL
#define IWDG1_KR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x00UL)
#define IWDG1_PR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x04UL)
#define IWDG1_RLR_REG          NS_REG32(IWDG1_BASE_ADDR + 0x08UL)
#define IWDG1_SR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x0CUL)

extern bool ns_mc02_bmi088_init(void);
extern bool ns_mc02_bmi088_poll_vmc(uint64_t now_us, ns_vmc_imu_t *out);
extern void ns_mc02_bmi088_get_ids(uint8_t *acc_id, uint8_t *gyro_id);

__attribute__((section(".ns_swd_mailbox"), used))
volatile ns_swd_mailbox_t g_ns_swd_mailbox;

volatile uint32_t g_ns_systick_ms = 0UL;

static ns_vehicle_config_t g_cfg;
static ns_diag_context_t   g_diag;
static ns_vmc_params_t     g_params;
static ns_vmc_state_t      g_state;
static ns_vmc_imu_t        g_imu;
static bool                g_hip_enabled_sent[4];
static bool                g_user_force_stop = false;
static bool                g_ch11_low_seen = false;
static bool                g_s2_center_seen = false; /* Safety: ignore CH8 until centered once */
static bool                g_spin_low_seen = false;  /* Safety: ignore CH6/CH12 spin until low once */

typedef struct {
    uint8_t  buf[64];
    uint8_t  idx;
    uint32_t last_byte_ms;
    uint32_t last_ch_ms;
    uint32_t last_link_ms;
    uint16_t ch[16];
    uint32_t rx_bytes;
    uint32_t ch_frames;
    uint8_t  lq;
    bool     valid;
    bool     link_seen;
} ns_crsf_rx_t;

static ns_crsf_rx_t g_rc;

/* Interrupt-driven 256-byte UART7 RX ring buffer (prevents 16-byte FIFO ORE at 420 kbps!) */
static volatile uint8_t  g_u7_ring[256];
static volatile uint8_t  g_u7_head = 0U;
static volatile uint8_t  g_u7_tail = 0U;
static volatile uint32_t g_u7_ore_cnt = 0UL;

void UART7_IRQHandler(void) {
    uint32_t isr = UART7_ISR_REG;
    if ((isr & 0x0FUL) != 0UL) {
        UART7_ICR_REG = 0x0FUL;
        g_u7_ore_cnt += 1UL;
    }
    while ((UART7_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t b = (uint8_t)(UART7_RDR_REG & 0xFFUL);
        uint8_t next = (uint8_t)(g_u7_head + 1U);
        if (next != g_u7_tail) {
            g_u7_ring[g_u7_head] = b;
            g_u7_head = next;
        }
    }
}

/* Non-blocking USART1 TX ring buffer (1024 B so #CAL snapshots never drop bytes) */
static char     g_tx_ring[1024];
static uint16_t g_tx_head = 0U;
static uint16_t g_tx_tail = 0U;
static bool     g_cal_req = false;

/* 200-frame (10 s @ 20 Hz) RAM flight recorder (send 'd' on COM22 to dump) */
typedef struct {
    uint32_t t_ms;
    uint8_t  mode;
    int16_t  phi_d10;
    int16_t  th_d10;
    int16_t  l_mm;
    int16_t  v_mms;
    int16_t  tw_l_d10;
    int16_t  tp_l_d10;
    int16_t  f0_l_d10;
} ns_vmc_log_t;

#define NS_VMC_LOG_CAP 400U /* 4.0 s @ 100 Hz (Nyquist 50 Hz -> zero 8 Hz aliasing!) */
static ns_vmc_log_t g_log[NS_VMC_LOG_CAP];
static uint16_t     g_log_count = 0U;
static uint16_t     g_log_head = 0U;
static bool         g_log_active = false;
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
    GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U)) | (1UL << 15U);
    moder = GPIOC_REGS->MODER;
    moder &= ~((3UL << 26U) | (3UL << 28U) | (3UL << 30U));
    moder |=  ((1UL << 26U) | (1UL << 28U) | (1UL << 30U));
    GPIOC_REGS->MODER = moder;
    GPIOA_REGS->MODER &= ~(3UL << 30U);
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~(3UL << 30U)) | (1UL << 30U);
}

static void ns_iwdg_init_100ms(void) {
    uint32_t guard = 500000UL;
    IWDG1_KR_REG  = 0x0000CCCCUL; /* Start IWDG1 */
    IWDG1_KR_REG  = 0x00005555UL; /* Enable register write */
    IWDG1_PR_REG  = 3UL;          /* /32 -> 32 kHz / 32 = 1 kHz */
    IWDG1_RLR_REG = 120UL;        /* ~120 ms timeout */
    while ((IWDG1_SR_REG != 0UL) && (guard > 0UL)) --guard;
    IWDG1_KR_REG  = 0x0000AAAAUL; /* Feed */
}

static void ns_iwdg_feed(void) {
    IWDG1_KR_REG = 0x0000AAAAUL;
}

static bool ns_fdcan1_init_normal_1mbps(void) {
    uint32_t timeout, i;
    volatile uint32_t *msg_ram = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    GPIOD_REGS->AFRL  = (GPIOD_REGS->AFRL  & ~0xFFUL) | 0x99UL;
    GPIOD_REGS->PUPDR = (GPIOD_REGS->PUPDR & ~0x0FUL) | 0x05UL;
    GPIOD_REGS->MODER = (GPIOD_REGS->MODER & ~0x0FUL) | 0x0AUL;

    RCC_CR_REG |= RCC_CR_HSEON;
    timeout = 2000000UL;
    while (((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) && (timeout > 0UL)) --timeout;
    if ((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) return false;

    RCC_D2CCIP1R_REG &= ~(3UL << 28U);
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;

    FDCAN_CCCR(FDCAN2_BASE_ADDR) |= FDCAN_CCCR_INIT;
    FDCAN_CCCR(FDCAN3_BASE_ADDR) |= FDCAN_CCCR_INIT;

    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_INIT;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) && (timeout > 0UL)) --timeout;
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_CCE;

    for (i = 0UL; i < (SRAMCAN_SIZE_BYTES / 4UL); ++i) msg_ram[i] = 0UL;

    FDCAN_NBTP(FDCAN1_BASE_ADDR)  = (3UL << 25U) | (0UL << 16U) | (18UL << 8U) | 3UL;
    FDCAN_GFC(FDCAN1_BASE_ADDR)   = 0UL;
    FDCAN_SIDFC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_XIDFC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_RXESC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_TXESC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_RXF0C(FDCAN1_BASE_ADDR) = (NS_RXF0_ELEMENTS << 16U) | 0UL;
    FDCAN_TXBC(FDCAN1_BASE_ADDR)  = (NS_TXBUF_COUNT << 24U) | (NS_TXBUF_OFFSET_WORDS << 2U);

    FDCAN_CCCR(FDCAN1_BASE_ADDR) = 0UL;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) && (timeout > 0UL)) --timeout;
    return ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL);
}

static bool ns_fdcan1_tx_frame(const ns_can_frame_t *f) {
    uint32_t txfqs = FDCAN_TXFQS(FDCAN1_BASE_ADDR);
    uint32_t put_idx;
    volatile uint32_t *el;
    if ((txfqs & (1UL << 21U)) != 0UL) return false;
    put_idx = (txfqs >> 16U) & 0x1FUL;
    el = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR +
         NS_TXBUF_OFFSET_WORDS + (put_idx * NS_TXBUF_WORDS_PER_EL);
    el[0] = ((f->can_id & 0x7FFUL) << 18U);
    el[1] = (((uint32_t)(f->dlc & 0x0FU)) << 16U);
    el[2] = ((uint32_t)f->data[0]) | ((uint32_t)f->data[1] << 8U) |
            ((uint32_t)f->data[2] << 16U) | ((uint32_t)f->data[3] << 24U);
    el[3] = ((uint32_t)f->data[4]) | ((uint32_t)f->data[5] << 8U) |
            ((uint32_t)f->data[6] << 16U) | ((uint32_t)f->data[7] << 24U);
    FDCAN_TXBAR(FDCAN1_BASE_ADDR) = (1UL << put_idx);
    return true;
}

#define USART1_ISR_REG_ERR_MASK 0x0FUL
#define USART1_ICR_REG          NS_REG32(USART1_BASE_ADDR + 0x20UL)

static void ns_fdcan1_recover_if_busoff(void) {
    uint32_t cccr = FDCAN_CCCR(FDCAN1_BASE_ADDR);
    uint32_t psr  = FDCAN_PSR(FDCAN1_BASE_ADDR);
    if (((psr & (1UL << 7U)) != 0UL) || ((cccr & FDCAN_CCCR_INIT) != 0UL)) {
        /* STM32H7 FDCAN hardware Bus-Off auto-recovery (129x11 recessive bits ~= 1.4 ms):
         * Prevents impact CAN glitches from permanently locking out 0xFD disable commands! */
        FDCAN_TXBCR(FDCAN1_BASE_ADDR) = 0xFFFFFFFFUL;
        FDCAN_IR(FDCAN1_BASE_ADDR)    = 0x3FC20008UL;
        FDCAN_CCCR(FDCAN1_BASE_ADDR)  = 0UL;
    }
}

static void ns_fdcan1_drain_rx(uint64_t now_us) {
    volatile const uint32_t *fifo = (volatile const uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    uint32_t guard = NS_RXF0_ELEMENTS;
    while (guard-- > 0UL) {
        uint32_t rxf0s = FDCAN_RXF0S(FDCAN1_BASE_ADDR);
        if ((rxf0s & 0x7FUL) == 0UL) break;
        uint32_t get_idx = (rxf0s >> 8U) & 0x3FUL;
        volatile const uint32_t *el = fifo + (get_idx * NS_RXF0_WORDS_PER_EL);
        uint32_t r0 = el[0], r1 = el[1], w2 = el[2], w3 = el[3];
        FDCAN_RXF0A(FDCAN1_BASE_ADDR) = get_idx;

        ns_can_frame_t f;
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

static void ns_usart1_init(void) {
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~(7UL << 3U)) | (3UL << 3U);
    RCC_APB2ENR_REG |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR_REG;
    GPIOA_REGS->AFRH  = (GPIOA_REGS->AFRH  & ~((0xFUL << 4U) | (0xFUL << 8U))) | ((7UL << 4U) | (7UL << 8U));
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~((3UL << 18U) | (3UL << 20U))) | ((1UL << 18U) | (1UL << 20U));
    GPIOA_REGS->MODER = (GPIOA_REGS->MODER & ~((3UL << 18U) | (3UL << 20U))) | ((2UL << 18U) | (2UL << 20U));
    USART1_CR1_REG = 0UL;
    USART1_BRR_REG = 556UL;
    USART1_CR1_REG = (USART_CR1_FIFOEN | USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
}

static void ns_uart7_init(void) {
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIOEEN;
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~7UL) | 3UL;
    RCC_APB1LENR_REG |= RCC_APB1LENR_UART7EN;
    (void)RCC_APB1LENR_REG;
    GPIOE_REGS->AFRL  = (GPIOE_REGS->AFRL  & ~(0xFUL << 28U)) | (7UL << 28U);
    GPIOE_REGS->PUPDR = (GPIOE_REGS->PUPDR & ~(3UL << 14U))   | (1UL << 14U);
    GPIOE_REGS->MODER = (GPIOE_REGS->MODER & ~(3UL << 14U))   | (2UL << 14U);
    UART7_CR1_REG = 0UL;
    UART7_BRR_REG = 152UL;
    UART7_ICR_REG = 0xFFFFFFFFUL;
    UART7_CR1_REG = (USART_CR1_FIFOEN | USART_CR1_RXNEIE | USART_CR1_RE | USART_CR1_UE);
    NVIC_ISER2_REG = (1UL << 18U); /* Enable UART7_IRQn (82) */
}

static void ns_uart_tx_pump(void) {
    while (g_tx_tail != g_tx_head && ((USART1_ISR_REG & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART1_TDR_REG = (uint8_t)g_tx_ring[g_tx_tail];
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & 1023U);
    }
}

static void ns_uart_puts(const char *s) {
    while (*s != '\0') {
        uint16_t next = (uint16_t)((g_tx_head + 1U) & 1023U);
        if (next == g_tx_tail) break;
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
    if (u == 0UL) { ns_uart_puts("0"); return; }
    while (u > 0UL && i < 15) { buf[i++] = (char)('0' + (u % 10UL)); u /= 10UL; }
    while (i > 0) { char c[2] = { buf[--i], '\0' }; ns_uart_puts(c); }
}

static void ns_uart_put_tenths(double val) {
    int32_t t = (int32_t)(val >= 0.0 ? (val * 10.0 + 0.5) : (val * 10.0 - 0.5));
    if (t < 0) { ns_uart_puts("-"); t = -t; }
    ns_uart_put_i32(t / 10); ns_uart_puts("."); ns_uart_put_i32(t % 10);
}

static uint8_t ns_crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0U, i, b;
    for (i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (b = 0U; b < 8U; ++b) crc = (uint8_t)((crc << 1U) ^ ((crc & 0x80U) ? 0xD5U : 0x00U));
    }
    return crc;
}

static void ns_uart7_poll_crsf(uint32_t now_ms) {
    while (g_u7_tail != g_u7_head) {
        uint8_t byte = g_u7_ring[g_u7_tail];
        g_u7_tail = (uint8_t)(g_u7_tail + 1U);
        g_rc.rx_bytes += 1UL;
        if (g_rc.idx > 0U && (now_ms - g_rc.last_byte_ms) > 3UL) g_rc.idx = 0U;
        g_rc.last_byte_ms = now_ms;
        if (g_rc.idx == 0U && byte != 0xC8U) continue;
        if (g_rc.idx < sizeof(g_rc.buf)) g_rc.buf[g_rc.idx++] = byte;
        else { g_rc.idx = 0U; continue; }
        if (g_rc.idx < 2U) continue;
        uint8_t flen = g_rc.buf[1];
        if (flen < 2U || flen > 62U) { g_rc.idx = 0U; continue; }
        if (g_rc.idx < (uint8_t)(flen + 2U)) continue;
        g_rc.idx = 0U;
        if (ns_crsf_crc8(&g_rc.buf[2], (uint8_t)(flen - 1U)) != g_rc.buf[flen + 1U]) continue;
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
                if (shift > 5UL) bits |= ((uint32_t)g_rc.buf[bytepos + 2U] << 16U);
                g_rc.ch[i] = (uint16_t)((bits >> shift) & 0x7FFUL);
            }
            g_rc.last_ch_ms = now_ms;
            g_rc.ch_frames += 1UL;
            g_rc.valid = true;
        }
    }
}

int main(void) {
    uint32_t next_ctrl_ms = 2UL;
    uint32_t last_log_ms = 0UL;
    uint32_t next_bb_ms = 0UL;
    uint32_t i;

    ns_board_force_safe_io();
    SYST_CSR_REG = 0UL;
    SYST_RVR_REG = 64000UL - 1UL;
    SYST_CVR_REG = 0UL;
    SYST_CSR_REG = 0x07UL;

    ns_usart1_init();
    ns_uart7_init();
    mc02_hi91_init();
    memset(&g_rc, 0, sizeof(g_rc));

    ns_config_init_stage07_baseline(&g_cfg);
    g_cfg.timeliness.passive_listen_stage = false;
    ns_diag_init(&g_diag, &g_cfg);
    ns_vmc_params_init_default(&g_params);
    ns_vmc_state_init(&g_state);

    {
        uint8_t aid = 0U, gid = 0U;
        bool bmi_ok = ns_mc02_bmi088_init();
        ns_mc02_bmi088_get_ids(&aid, &gid);
        (void)ns_fdcan1_init_normal_1mbps();
        ns_iwdg_init_100ms();
        ns_uart_puts("[NS-VMC-LQR] Run-14 ready bmi=");
        ns_uart_put_i32(bmi_ok ? 1 : 0);
        ns_uart_puts(" aid="); ns_uart_put_i32((int32_t)aid);
        ns_uart_puts(" gid="); ns_uart_put_i32((int32_t)gid);
        ns_uart_puts("\r\n");
    }

    for (;;) {
        uint32_t now_ms = g_ns_systick_ms;
        uint64_t now_us = (uint64_t)now_ms * 1000ULL;

        if ((GPIOA_REGS->IDR & (1UL << 15U)) == 0UL) {
            g_user_force_stop = true;
        }
        if ((USART1_ISR_REG & USART1_ISR_REG_ERR_MASK) != 0UL) {
            USART1_ICR_REG = USART1_ISR_REG_ERR_MASK;
        }
        while ((USART1_ISR_REG & USART_ISR_RXNE) != 0UL) {
            uint8_t ch = (uint8_t)(USART1_RDR_REG & 0xFFUL);
            if (ch == 'x' || ch == 'X' || ch == ' ') g_user_force_stop = true;
            else if (ch == 'c' || ch == 'C') g_cal_req = true;
            else if (ch == 'd' || ch == 'D') {
                if (g_log_count > 0U && g_dump_rem == 0U) {
                    g_dump_rem = g_log_count;
                    g_dump_idx = (g_log_count < NS_VMC_LOG_CAP) ? 0U : g_log_head;
                    ns_uart_puts("#VMC_LOG_START t_ms,mode,phi,th,L_mm,v_mms,twA,tpNm,f0N\r\n");
                } else if (g_log_count == 0U) {
                    ns_uart_puts("#VMC_LOG_EMPTY\r\n");
                }
            }
        }

        ns_uart_tx_pump();
        ns_uart7_poll_crsf(now_ms);
        mc02_hi91_poll(now_ms);
        ns_fdcan1_recover_if_busoff();
        ns_fdcan1_drain_rx(now_us);

        if ((int32_t)(now_ms - next_ctrl_ms) >= 0) {
            ns_vmc_request_t req;
            ns_vmc_output_t  out;
            ns_can_frame_t   tx;
            bool rc_ok;

            /* Exact deadline-based 500.0 Hz scheduling (prevents 92.66 Hz drift!) */
            do { next_ctrl_ms += 2UL; } while ((int32_t)(now_ms - next_ctrl_ms) >= 0);
            ns_iwdg_feed();
            (void)ns_mc02_bmi088_poll_vmc(now_us, &g_imu);

            rc_ok = g_rc.valid && ((now_ms - g_rc.last_ch_ms) <= 150UL) &&
                    (!g_rc.link_seen || (g_rc.lq > 0U && (now_ms - g_rc.last_link_ms) <= 1200UL));
            if (rc_ok && g_rc.ch[10] >= 172U && g_rc.ch[10] <= 430U) {
                g_ch11_low_seen = true;
                g_user_force_stop = false; /* CH11 low clears software emergency stop */
            }
            if (!rc_ok) {
                g_ch11_low_seen = false;
                g_spin_low_seen = false;
            }
            if (rc_ok && g_rc.ch[7] >= 760U && g_rc.ch[7] <= 1220U) {
                g_s2_center_seen = true;
            }
            if (rc_ok && g_rc.ch[11] <= 600U) {
                g_spin_low_seen = true;
            }

            memset(&req, 0, sizeof(req));
            req.rc_fresh          = rc_ok && !g_user_force_stop;
            req.arm_ch11_high     = rc_ok && g_ch11_low_seen && (g_rc.ch[10] >= 1500U && g_rc.ch[10] <= 1811U);
            req.engage_ch5_high   = rc_ok && (g_rc.ch[4] >= 1550U && g_rc.ch[4] <= 1811U);
            req.spin_top_enable   = rc_ok && g_spin_low_seen && (g_rc.ch[11] >= 1500U && g_rc.ch[11] <= 1811U);
            req.boost_enable      = false; /* CH6 disabled per user request */
            req.combat_aux_enable = false; /* CH10 disabled per user request */
            req.cmd_leg_l_m       = g_params.leg_len_min_m;
            req.cmd_leg_r_m       = g_params.leg_len_min_m;
            req.power_limit_scale = 1.0;

            if (rc_ok) {
                double drive = ((double)((int32_t)g_rc.ch[1] - 992)) / 820.0;
                double turn  = ((double)((int32_t)g_rc.ch[0] - 992)) / 820.0;
                double leg_u = ((double)(1811 - (int32_t)g_rc.ch[6])) / (1811.0 - 172.0);
                double s2_u  = ((double)((int32_t)g_rc.ch[7] - 992)) / 820.0;
                bool   sd_mid = (g_rc.ch[8] >= 700U && g_rc.ch[8] <= 1300U); /* SD (CH9) middle = force level! */
                if (drive > -0.06 && drive < 0.06) drive = 0.0;
                if (turn  > -0.06 && turn  < 0.06) turn  = 0.0;
                if (s2_u  > -0.10 && s2_u  < 0.10) s2_u  = 0.0;
                if (drive >  1.0) drive =  1.0; else if (drive < -1.0) drive = -1.0;
                if (turn  >  1.0) turn  =  1.0; else if (turn  < -1.0) turn  = -1.0;
                if (s2_u  >  1.0) s2_u  =  1.0; else if (s2_u  < -1.0) s2_u  = -1.0;
                if (leg_u <  0.0) leg_u =  0.0; else if (leg_u >  1.0) leg_u =  1.0;
                double l_cmd = g_params.leg_len_min_m +
                               leg_u * (g_params.leg_len_max_m - g_params.leg_len_min_m);
                if (req.spin_top_enable) {
                    /* During Spin-Top: CH2 = operator forward/back, CH1 = operator left/right strafe! */
                    req.cmd_vel_mps    =  drive * g_params.spin_max_vel_mps;
                    req.cmd_strafe_mps = -turn  * g_params.spin_max_vel_mps;
                    req.cmd_yaw_rads   =  0.0;
                } else {
                    req.cmd_vel_mps    =  drive * (req.boost_enable ? 2.00 : 1.50);
                    req.cmd_strafe_mps =  0.0;
                    req.cmd_yaw_rads   = -turn  * 2.40;
                }
                req.cmd_leg_l_m      =  l_cmd;
                req.cmd_leg_r_m      =  l_cmd;
                /* SD (CH9) middle ALWAYS forces legs symmetrically level (overrides S2)! */
                req.cmd_roll_ref_rad =  (!sd_mid && g_s2_center_seen)
                                            ? (s2_u * g_params.roll_ref_max_rad)
                                            : 0.0;
            }

            ns_vmc_lqr_step(&g_state, &g_params, &g_diag, &g_imu, &req, now_us, &out);

            for (i = 0UL; i < 4UL; ++i) {
                uint16_t esc_id = (uint16_t)(3U + i);
                if (!out.hip_enable[i]) {
                    g_hip_enabled_sent[i] = false;
                    ns_can_encode_dm_disable(esc_id, &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                } else if (!g_hip_enabled_sent[i]) {
                    g_hip_enabled_sent[i] = true;
                    ns_can_encode_dm_enable(esc_id, &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                } else {
                    ns_can_encode_dm_mit(esc_id, out.hip_p_des_raw[i], 0.0,
                                         out.hip_kp[i], out.hip_kd[i], out.hip_tff_nm[i],
                                         12.5, 45.0, 54.0, &tx);
                    (void)ns_fdcan1_tx_frame(&tx);
                }
            }

            ns_can_encode_c620_0x200(out.wheel_c620_raw[0], out.wheel_c620_raw[1], 0, 0, &tx);
            (void)ns_fdcan1_tx_frame(&tx);

            if (out.mode == NS_VMC_MODE_STAND_UP || out.mode == NS_VMC_MODE_BALANCE) {
                if (!g_log_active) {
                    g_log_count = 0U; g_log_head = 0U; next_bb_ms = now_ms; g_log_active = true;
                }
                if ((int32_t)(now_ms - next_bb_ms) >= 0) { /* Exact 100.0 Hz deadline scheduling */
                    ns_vmc_log_t *e = &g_log[g_log_head];
                    do { next_bb_ms += 10UL; } while ((int32_t)(now_ms - next_bb_ms) >= 0);
                    e->t_ms     = out.mode_elapsed_ms;
                    e->mode     = (uint8_t)out.mode;
                    e->phi_d10  = (int16_t)(out.pitch_err_deg * 10.0);
                    e->th_d10   = (int16_t)(out.theta_world_deg * 10.0);
                    e->l_mm     = (int16_t)(out.leg_l.L0_m * 1000.0);
                    e->v_mms    = (int16_t)(out.vel_est_mps * 1000.0);
                    e->tw_l_d10 = (int16_t)(out.wheel_out_amps[0] * 10.0);
                    e->tp_l_d10 = (int16_t)(out.tp_nm[0] * 10.0);
                    e->f0_l_d10 = (int16_t)(out.f0_n[0] * 10.0);
                    g_log_head = (uint16_t)((g_log_head + 1U) % NS_VMC_LOG_CAP);
                    if (g_log_count < NS_VMC_LOG_CAP) ++g_log_count;
                }
            } else {
                g_log_active = false;
            }

            if (g_cal_req) {
                uint32_t ci;
                g_cal_req = false;
                ns_uart_puts("#CAL_IMU p_raw="); ns_uart_put_tenths(g_imu.pitch_rad * NS_RAD_TO_DEG);
                ns_uart_puts(" r_raw="); ns_uart_put_tenths(g_imu.roll_rad * NS_RAD_TO_DEG);
                ns_uart_puts(" dp="); ns_uart_put_tenths(g_imu.pitch_rate_rad_s * NS_RAD_TO_DEG);
                ns_uart_puts(" dr="); ns_uart_put_tenths(g_imu.roll_rate_rad_s * NS_RAD_TO_DEG);
                ns_uart_puts(" phi_e="); ns_uart_put_tenths(out.pitch_err_deg);
                ns_uart_puts(" tr="); ns_uart_put_tenths(g_state.online_trim_rad * NS_RAD_TO_DEG);
                ns_uart_puts(" pos="); ns_uart_put_i32((int32_t)(out.pos_m * 1000.0));
                ns_uart_puts("\r\n#CAL_LEG L="); ns_uart_put_i32((int32_t)(out.leg_l.L0_m * 1000.0));
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)(out.leg_r.L0_m * 1000.0));
                ns_uart_puts(" th0="); ns_uart_put_tenths(out.leg_l.theta0_rad * NS_RAD_TO_DEG);
                ns_uart_puts("/"); ns_uart_put_tenths(out.leg_r.theta0_rad * NS_RAD_TO_DEG);
                ns_uart_puts(" th="); ns_uart_put_tenths(out.theta_world_deg);
                ns_uart_puts(" FN="); ns_uart_put_tenths(out.fn_left_n);
                ns_uart_puts("/"); ns_uart_put_tenths(out.fn_right_n);
                ns_uart_puts(" F0="); ns_uart_put_tenths(out.f0_n[0]);
                ns_uart_puts("/"); ns_uart_put_tenths(out.f0_n[1]);
                ns_uart_puts("\r\n#CAL_RC");
                for (ci = 0UL; ci < 12UL; ++ci) {
                    ns_uart_puts(" "); ns_uart_put_i32((int32_t)(ci + 1UL));
                    ns_uart_puts(":"); ns_uart_put_i32((int32_t)g_rc.ch[ci]);
                }
                ns_uart_puts("\r\n");
            } else if (g_dump_rem > 0U && ((now_ms - last_log_ms) >= 24UL)) {
                const ns_vmc_log_t *e = &g_log[g_dump_idx];
                last_log_ms = now_ms;
                ns_uart_puts("@VL,");
                ns_uart_put_i32((int32_t)e->t_ms); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->mode); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->phi_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->th_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->l_mm); ns_uart_puts(",");
                ns_uart_put_i32((int32_t)e->v_mms); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->tw_l_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->tp_l_d10 * 0.1); ns_uart_puts(",");
                ns_uart_put_tenths((double)e->f0_l_d10 * 0.1); ns_uart_puts("\r\n");
                g_dump_idx = (uint16_t)((g_dump_idx + 1U) % NS_VMC_LOG_CAP);
                --g_dump_rem;
                if (g_dump_rem == 0U) ns_uart_puts("#VMC_LOG_END\r\n");
            } else if ((now_ms - last_log_ms) >= 100UL) {
                last_log_ms = now_ms;
                ns_uart_puts("["); ns_uart_puts(ns_vmc_mode_str(out.mode)); ns_uart_puts("] ");
                ns_uart_puts("phi="); ns_uart_put_tenths(out.pitch_err_deg);
                ns_uart_puts(" rol="); ns_uart_put_tenths(out.roll_deg);
                ns_uart_puts(" th="); ns_uart_put_tenths(out.theta_world_deg);
                ns_uart_puts(" L="); ns_uart_put_i32((int32_t)(out.leg_l.L0_m * 1000.0));
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)(out.leg_r.L0_m * 1000.0));
                ns_uart_puts(" v="); ns_uart_put_i32((int32_t)(out.vel_est_mps * 1000.0));
                ns_uart_puts(" A="); ns_uart_put_tenths(out.wheel_out_amps[0]);
                ns_uart_puts("/"); ns_uart_put_tenths(out.wheel_out_amps[1]);
                ns_uart_puts(" Tp="); ns_uart_put_tenths(out.tp_nm[0]);
                ns_uart_puts(" F0="); ns_uart_put_i32((int32_t)out.f0_n[0]);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)out.f0_n[1]);
                ns_uart_puts(" sp="); ns_uart_put_i32(out.spin_active ? 1 : 0);
                ns_uart_puts(" lock="); ns_uart_put_i32((int32_t)out.lock_mask);
                ns_uart_puts(" rc="); ns_uart_put_i32(rc_ok ? 1 : 0);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_rc.lq);
                ns_uart_puts(" c11="); ns_uart_put_i32((int32_t)g_rc.ch[10]);
                ns_uart_puts(" c5="); ns_uart_put_i32((int32_t)g_rc.ch[4]);
                ns_uart_puts(" rx="); ns_uart_put_i32((int32_t)g_rc.rx_bytes);
                ns_uart_puts("\r\n");
                if (out.mode == NS_VMC_MODE_PREVIEW || out.mode == NS_VMC_MODE_FAULT_LATCHED) {
                    static uint32_t last_hi_ms = 0UL;
                    if ((now_ms - last_hi_ms) >= 400UL) {
                        const ns_hi91_t *h = mc02_hi91_latest();
                        uint8_t raw[32];
                        uint32_t rn = mc02_hi91_sample_raw(raw);
                        uint16_t stog = 0U, slvl = 0U;
                        uint32_t ri;
                        mc02_hi91_get_scan(&stog, &slvl);
                        last_hi_ms = now_ms;
                        ns_uart_puts("[HI91] bd="); ns_uart_put_i32((int32_t)mc02_hi91_baud());
                        ns_uart_puts(" sw="); ns_uart_put_i32((int32_t)mc02_hi91_swap());
                        ns_uart_puts(" rx="); ns_uart_put_i32((int32_t)mc02_hi91_bytes());
                        ns_uart_puts(" er="); ns_uart_put_i32((int32_t)mc02_hi91_errors());
                        ns_uart_puts(" frm="); ns_uart_put_i32((int32_t)h->frames);
                        ns_uart_puts(" fr="); ns_uart_put_i32(ns_hi91_fresh(h, now_ms) ? 1 : 0);
                        ns_uart_puts(" tog="); ns_uart_put_i32((int32_t)stog);
                        ns_uart_puts(" lvl="); ns_uart_put_i32((int32_t)slvl);
                        if (h->frames > 0UL) {
                            ns_uart_puts(" rpy="); ns_uart_put_tenths((double)h->rpy_deg[0]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->rpy_deg[1]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->rpy_deg[2]);
                            ns_uart_puts(" gyr="); ns_uart_put_tenths((double)h->gyro_dps[0]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->gyro_dps[1]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->gyro_dps[2]);
                            ns_uart_puts(" acc="); ns_uart_put_tenths((double)h->accel_g[0]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->accel_g[1]);
                            ns_uart_puts("/"); ns_uart_put_tenths((double)h->accel_g[2]);
                        } else if (rn > 0UL) {
                            ns_uart_puts(" raw=");
                            for (ri = 0UL; ri < rn && ri < 24UL; ++ri) {
                                char c[2] = { (raw[ri] >= 32U && raw[ri] <= 126U) ? (char)raw[ri] : '.', '\0' };
                                ns_uart_puts(c);
                            }
                        }
                        ns_uart_puts("\r\n");
                    }
                }
            }
        }
    }
}
