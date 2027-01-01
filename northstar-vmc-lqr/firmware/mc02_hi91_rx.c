#include "mc02_hi91_rx.h"
#include "stm32h723_mc02_regs.h"

/* STM32H723 USART10 shares USART1's 64 MHz HSI kernel selection (RCC_D2CCIP2R[5:3] = 3).
 * MC02 P15 connector: 1=5V, 2=GND, 3=PE2 (RX, AF4), 4=PE3 (TX, AF4).
 * Purely PASSIVE high-throughput receiver (handles 1000 Hz HI91 @ 921600 baud = 82 KB/s!). */
#define GPIOE          ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define U10(off)       NS_REG32(0x40011C00UL + (off))
#define U10_CR1        U10(0x00UL)
#define U10_CR2        U10(0x04UL)
#define U10_CR3        U10(0x08UL)
#define U10_BRR        U10(0x0CUL)
#define U10_ISR        U10(0x1CUL)
#define U10_ICR        U10(0x20UL)
#define U10_RDR        U10(0x24UL)
#define U10_RX_READY   (1UL << 5)
#define U10_RX_ERRORS  0x0FUL
#define U10_HARD_ERR   ((1UL << 1) | (1UL << 3)) /* FE | ORE only (ignore benign NE noise flag) */
#define U10_IDLE       (1UL << 4)
#define U10_IRQ        156U
#define NVIC_ISER(n)   NS_REG32(0xE000E100UL + 4UL * ((n) / 32U))
#define NVIC_IPR(n)    (*(volatile uint8_t *)(uintptr_t)(0xE000E400UL + (n)))

extern volatile uint32_t g_ns_systick_ms;
/* 2048-byte ring = 25 full HI91 frames (~25 ms @ 1000 Hz) so 2 ms control ticks NEVER overflow! */
enum { RING_MASK = 2047U };
typedef struct { uint32_t ms; uint8_t byte; } rx_item_t;
static volatile rx_item_t ring[RING_MASK + 1U];
static volatile uint32_t head, tail, errors, err_fe, err_ore, err_full, bytes;
static ns_hi91_t imu;

typedef struct {
    uint32_t baud;
    uint32_t brr;
    uint8_t  swap;
} u10_prof_t;

/* Verified HI14R on UART10: 921600 8N1 normal (sw=0) FIRST for instant lock! */
static const u10_prof_t k_profs[4] = {
    { 921600UL,  69UL, 0U },
    { 115200UL, 556UL, 0U },
    { 460800UL, 139UL, 0U },
    { 230400UL, 278UL, 0U }
};

static uint8_t  g_prof_idx = 0U;
static bool     g_baud_locked = false;
static uint32_t g_probe_ms = 0UL;
static uint8_t  g_raw_tail[32];
static uint8_t  g_raw_n = 0U;

static void u10_set_prof(uint8_t idx) {
    const u10_prof_t *p = &k_profs[idx & 3U];
    U10_CR1 = 0UL;
    U10_CR2 = p->swap ? (1UL << 15) : 0UL;
    U10_BRR = p->brr;
    /* RXFTIE(28) | RXFTCFG=1/2 FIFO = 8 bytes (2 << 25) | ONEBIT(11) */
    U10_CR3 = (1UL << 28) | (2UL << 25) | (1UL << 11);
    U10_ICR = U10_RX_ERRORS | U10_IDLE;
    head = 0UL;
    tail = 0UL;
    errors = 0UL;
    err_fe = 0UL;
    err_ore = 0UL;
    err_full = 0UL;
    g_raw_n = 0U;
    /* Pure RX only (no TE): FIFOEN(29) | IDLEIE(4) | RE(2) | UE(0) (use RXFTIE 8-byte batching instead of per-byte RXFNEIE!) */
    U10_CR1 = (1UL << 29) | (1UL << 4) | (1UL << 2) | 1UL;
}

void mc02_hi91_init(void) {
    RCC_AHB4ENR_REG |= (1UL << 4);
    RCC_APB2ENR_REG |= (1UL << 7);
    (void)RCC_APB2ENR_REG;
    /* PE2 = USART10_RX (AF4), PE3 = AF4 idle (TE=0) */
    GPIOE->AFRL  = (GPIOE->AFRL  & ~((15UL << 8) | (15UL << 12))) | ((4UL << 8) | (4UL << 12));
    GPIOE->PUPDR = (GPIOE->PUPDR & ~((3UL << 4)  | (3UL << 6)))   | ((1UL << 4) | (1UL << 6));
    GPIOE->MODER = (GPIOE->MODER & ~((3UL << 4)  | (3UL << 6)))   | ((2UL << 4) | (2UL << 6));
    /* High priority (0x20) so 921600 baud (10.8 us/byte, 173 us/16B FIFO) NEVER overruns! */
    NVIC_IPR(U10_IRQ) = 0x20U;
    NVIC_ISER(U10_IRQ) = 1UL << (U10_IRQ % 32U);
    g_prof_idx = 0U;
    g_baud_locked = false;
    g_probe_ms = g_ns_systick_ms;
    u10_set_prof(g_prof_idx);
}

void USART10_IRQHandler(void) {
    const uint32_t ms = g_ns_systick_ms;
    for (unsigned i = 0; i < 32U; ++i) {
        const uint32_t flags = U10_ISR;
        if (flags & (U10_IDLE | U10_RX_ERRORS)) {
            U10_ICR = flags & (U10_IDLE | U10_RX_ERRORS);
            if (flags & (1UL << 1)) ++err_fe;
            if (flags & (1UL << 3)) ++err_ore;
            if (flags & U10_HARD_ERR) ++errors;
        }
        if (!(flags & U10_RX_READY)) break;
        const uint8_t byte = (uint8_t)U10_RDR;
        ++bytes;
        if (flags & U10_HARD_ERR) continue;
        const uint32_t next = (head + 1U) & RING_MASK;
        if (next == tail) { ++errors; ++err_full; continue; }
        ring[head].ms = ms;
        ring[head].byte = byte;
        head = next;
    }
}

void mc02_hi91_poll(uint32_t now_ms) {
    /* Drain entire ring per poll so 1000 Hz @ 921600 never backs up */
    for (unsigned i = 0; i < 2048U; ++i) {
        if (tail == head) break;
        const rx_item_t item = ring[tail];
        tail = (tail + 1U) & RING_MASK;
        if (g_raw_n < 32U) {
            g_raw_tail[g_raw_n++] = item.byte;
        }
        ns_hi91_feed(&imu, item.byte, item.ms);
    }

    if (imu.frames >= 3UL) {
        g_baud_locked = true;
    } else if (!g_baud_locked) {
        if ((now_ms - g_probe_ms) >= 900UL) {
            g_probe_ms = now_ms;
            g_prof_idx = (uint8_t)((g_prof_idx + 1U) & 3U);
            u10_set_prof(g_prof_idx);
        }
    }
}

const ns_hi91_t *mc02_hi91_latest(void) { return &imu; }
uint32_t mc02_hi91_errors(void) { return errors; }
void mc02_hi91_error_detail(uint32_t *fe, uint32_t *ore, uint32_t *full) {
    if (fe) *fe = err_fe;
    if (ore) *ore = err_ore;
    if (full) *full = err_full;
}
uint32_t mc02_hi91_bytes(void) { return bytes; }
uint32_t mc02_hi91_baud(void) { return k_profs[g_prof_idx & 3U].baud; }
uint32_t mc02_hi91_swap(void) { return (uint32_t)k_profs[g_prof_idx & 3U].swap; }
uint32_t mc02_hi91_sample_raw(uint8_t out[32]) {
    uint32_t i, n = g_raw_n;
    for (i = 0UL; i < n; ++i) out[i] = g_raw_tail[i];
    return n;
}
void mc02_hi91_get_scan(uint16_t *tog_mask, uint16_t *lvl_mask) {
    if (tog_mask) *tog_mask = 0U;
    if (lvl_mask) *lvl_mask = (uint16_t)((GPIOE->IDR >> 2U) & 3UL);
}
