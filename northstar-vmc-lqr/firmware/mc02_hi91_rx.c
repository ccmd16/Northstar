#include "mc02_hi91_rx.h"
#include "stm32h723_mc02_regs.h"

/* STM32H723 USART10 shares USART1's 64 MHz HSI kernel selection (RCC_D2CCIP2R[5:3] = 3).
 * MC02 P15 connector: 1=5V, 2=GND, 3=PE2 (RX, AF4), 4=PE3 (TX, AF4). */
#define GPIOB          ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)
#define GPIOD          ((ns_gpio_regs_t *)(uintptr_t)0x58020C00UL)
#define GPIOE          ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define U10(off)       NS_REG32(0x40011C00UL + (off))
#define U10_CR1        U10(0x00UL)
#define U10_CR2        U10(0x04UL)
#define U10_CR3        U10(0x08UL)
#define U10_BRR        U10(0x0CUL)
#define U10_ISR        U10(0x1CUL)
#define U10_ICR        U10(0x20UL)
#define U10_RDR        U10(0x24UL)
#define U10_TDR        U10(0x28UL)
#define U10_RX_READY   (1UL << 5)
#define U10_TX_EMPTY   (1UL << 7)
#define U10_RX_ERRORS  0x0FUL
#define U10_IDLE       (1UL << 4)
#define U10_IRQ        156U
#define NVIC_ISER(n)   NS_REG32(0xE000E100UL + 4UL * ((n) / 32U))
#define NVIC_IPR(n)    (*(volatile uint8_t *)(uintptr_t)(0xE000E400UL + (n)))

extern volatile uint32_t g_ns_systick_ms;
enum { RING_MASK = 511U };
typedef struct { uint32_t ms; uint8_t byte; } rx_item_t;
static volatile rx_item_t ring[RING_MASK + 1U];
static volatile uint32_t head, tail, errors, bytes;
static ns_hi91_t imu;

/* Scan profiles: {baud, brr_64MHz, cr2_swap} */
typedef struct {
    uint32_t baud;
    uint32_t brr;
    uint8_t  swap;
} u10_prof_t;

static const u10_prof_t k_profs[6] = {
    { 921600UL,  69UL, 0U },
    { 115200UL, 556UL, 0U },
    { 921600UL,  69UL, 1U },
    { 115200UL, 556UL, 1U },
    { 460800UL, 139UL, 0U },
    { 230400UL, 278UL, 0U }
};

static uint8_t  g_prof_idx = 0U;
static bool     g_baud_locked = false;
static uint32_t g_probe_ms = 0UL;
static uint8_t  g_wake_stage = 0U;
static uint8_t  g_raw_tail[32];
static uint8_t  g_raw_n = 0U;

/* All-port pin activity scanner bit assignments:
 * b0=PE2(U10_RX), b1=PE3(U10_TX), b2=PE0(U8_RX), b3=PE1(U8_TX),
 * b4=PD2(U5_SBUS), b5=PD6(U2_485RX), b6=PD9(U3_485RX),
 * b7=PD12(CAN3_RX), b8=PD13(CAN3_TX), b9=PD14(U9_RX), b10=PD15(U9_TX) */
static uint16_t g_scan_tog = 0U;
static uint16_t g_scan_lvl = 0U;
static uint32_t g_last_scan_ms = 0UL;

static uint16_t sample_all_uart_pins(void) {
    uint32_t pe = GPIOE->IDR;
    uint32_t pd = GPIOD->IDR;
    uint16_t m = 0U;
    if (pe & (1UL << 2))  m |= (1U << 0);
    if (pe & (1UL << 3))  m |= (1U << 1);
    if (pe & (1UL << 0))  m |= (1U << 2);
    if (pe & (1UL << 1))  m |= (1U << 3);
    if (pd & (1UL << 2))  m |= (1U << 4);
    if (pd & (1UL << 6))  m |= (1U << 5);
    if (pd & (1UL << 9))  m |= (1U << 6);
    if (pd & (1UL << 12)) m |= (1U << 7);
    if (pd & (1UL << 13)) m |= (1U << 8);
    if (pd & (1UL << 14)) m |= (1U << 9);
    if (pd & (1UL << 15)) m |= (1U << 10);
    return m;
}

static void init_aux_uart_pin_monitor(void) {
    RCC_AHB4ENR_REG |= (1UL << 1) | (1UL << 3) | (1UL << 4);
    (void)RCC_AHB4ENR_REG;
    /* Enable RS485 receivers passively: PD4=0 (USART2_DE), PB14=0 (USART3_DE) */
    GPIOD->MODER = (GPIOD->MODER & ~(3UL << 8))  | (1UL << 8);
    GPIOD->BSRR  = (1UL << (4U + 16U));
    GPIOB->MODER = (GPIOB->MODER & ~(3UL << 28)) | (1UL << 28);
    GPIOB->BSRR  = (1UL << (14U + 16U));

    /* Set unused UART/CAN3 pins to digital input with weak pull-down so floating=0,
     * active idle-high TTL UART=1, and any UART TX frame shows clear bit toggles! */
    /* PE0, PE1 (UART8) */
    GPIOE->MODER &= ~((3UL << 0) | (3UL << 2));
    GPIOE->PUPDR  = (GPIOE->PUPDR & ~((3UL << 0) | (3UL << 2))) | ((2UL << 0) | (2UL << 2));
    /* PD2 (UART5), PD6 (USART2_RX), PD9 (USART3_RX), PD12/13 (CAN3), PD14/15 (UART9) */
    GPIOD->MODER &= ~((3UL << 4) | (3UL << 12) | (3UL << 18) | (3UL << 24) | (3UL << 26) | (3UL << 28) | (3UL << 30));
    GPIOD->PUPDR  = (GPIOD->PUPDR & ~((3UL << 4) | (3UL << 12) | (3UL << 18) | (3UL << 24) | (3UL << 26) | (3UL << 28) | (3UL << 30)))
                  | ((2UL << 4) | (2UL << 12) | (2UL << 18) | (2UL << 24) | (2UL << 26) | (2UL << 28) | (2UL << 30));
}

static void u10_set_prof(uint8_t idx) {
    const u10_prof_t *p = &k_profs[idx % 6U];
    U10_CR1 = 0UL;
    U10_CR2 = p->swap ? (1UL << 15) : 0UL;
    U10_BRR = p->brr;
    U10_CR3 = (1UL << 28) | (1UL << 25) | 1UL;
    U10_ICR = U10_RX_ERRORS | U10_IDLE;
    head = 0UL;
    tail = 0UL;
    g_raw_n = 0U;
    g_wake_stage = 0U;
    /* FIFOEN(29) | RXFNEIE(5) | IDLEIE(4) | TE(3) | RE(2) | UE(0) */
    U10_CR1 = (1UL << 29) | (1UL << 5) | (1UL << 4) | (1UL << 3) | (1UL << 2) | 1UL;
}

static void u10_tx_str(const char *s) {
    while (*s != '\0') {
        uint32_t guard = 50000UL;
        while (((U10_ISR & U10_TX_EMPTY) == 0UL) && (guard > 0UL)) --guard;
        if (guard == 0UL) break;
        U10_TDR = (uint8_t)(*s++);
    }
}

void mc02_hi91_init(void) {
    init_aux_uart_pin_monitor();
    RCC_APB2ENR_REG |= (1UL << 7);
    (void)RCC_APB2ENR_REG;
    /* PE2 = USART10_RX (AF4), PE3 = USART10_TX (AF4) */
    GPIOE->AFRL  = (GPIOE->AFRL  & ~((15UL << 8) | (15UL << 12))) | ((4UL << 8) | (4UL << 12));
    GPIOE->PUPDR = (GPIOE->PUPDR & ~((3UL << 4)  | (3UL << 6)))   | ((1UL << 4) | (1UL << 6));
    GPIOE->MODER = (GPIOE->MODER & ~((3UL << 4)  | (3UL << 6)))   | ((2UL << 4) | (2UL << 6));
    NVIC_IPR(U10_IRQ) = 0xE0U;
    NVIC_ISER(U10_IRQ) = 1UL << (U10_IRQ % 32U);
    g_prof_idx = 0U;
    g_baud_locked = false;
    g_probe_ms = g_ns_systick_ms;
    u10_set_prof(g_prof_idx);
}

void USART10_IRQHandler(void) {
    const uint32_t ms = g_ns_systick_ms;
    for (unsigned i = 0; i < 16U; ++i) {
        const uint32_t flags = U10_ISR;
        if (flags & (U10_IDLE | U10_RX_ERRORS)) {
            U10_ICR = flags & (U10_IDLE | U10_RX_ERRORS);
            if (flags & U10_RX_ERRORS) ++errors;
        }
        if (!(flags & U10_RX_READY)) break;
        const uint8_t byte = (uint8_t)U10_RDR;
        ++bytes;
        const uint32_t next = (head + 1U) & RING_MASK;
        if (next == tail) { ++errors; continue; }
        if (flags & U10_RX_ERRORS) continue;
        ring[head].ms = ms;
        ring[head].byte = byte;
        head = next;
    }
}

void mc02_hi91_poll(uint32_t now_ms) {
    static uint32_t seen;
    for (unsigned i = 0; i < 64U; ++i) {
        const uint32_t count = errors;
        if (seen != count) {
            seen = count;
            tail = head;
            ns_hi91_gap(&imu);
            break;
        }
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
        /* Rapid 2000-sample (~0.2 ms) pin burst every 250 ms to detect active UART TX on ANY port! */
        if ((now_ms - g_last_scan_ms) >= 250UL) {
            uint16_t or_m = 0U, and_m = 0xFFFFU;
            uint32_t k;
            g_last_scan_ms = now_ms;
            for (k = 0UL; k < 2000UL; ++k) {
                uint16_t v = sample_all_uart_pins();
                or_m |= v;
                and_m &= v;
            }
            g_scan_lvl = or_m;
            g_scan_tog |= (uint16_t)(or_m ^ and_m);
        }

        uint32_t dt = now_ms - g_probe_ms;
        /* Passive listen 400 ms, then send non-destructive HiPNUC wake/query commands (NO LOG DISABLE / NO SAVECONFIG!) */
        if (g_wake_stage == 0U && dt >= 400UL) {
            g_wake_stage = 1U;
            u10_tx_str("LOG ENABLE\r\n");
        } else if (g_wake_stage == 1U && dt >= 800UL) {
            g_wake_stage = 2U;
            u10_tx_str("LOG VERSION\r\n");
        } else if (g_wake_stage == 2U && dt >= 1200UL) {
            g_wake_stage = 3U;
            u10_tx_str("LOG HI91 ONTIME 0.01\r\n");
        } else if (g_wake_stage == 3U && dt >= 1600UL) {
            g_wake_stage = 4U;
            u10_tx_str("LOG COM1 HI91 ONTIME 0.01\r\n");
        } else if (dt >= 2400UL) {
            g_probe_ms = now_ms;
            g_prof_idx = (uint8_t)((g_prof_idx + 1U) % 6U);
            u10_set_prof(g_prof_idx);
        }
    }
}

const ns_hi91_t *mc02_hi91_latest(void) { return &imu; }
uint32_t mc02_hi91_errors(void) { return errors; }
uint32_t mc02_hi91_bytes(void) { return bytes; }
uint32_t mc02_hi91_baud(void) { return k_profs[g_prof_idx % 6U].baud; }
uint32_t mc02_hi91_swap(void) { return (uint32_t)k_profs[g_prof_idx % 6U].swap; }
uint32_t mc02_hi91_sample_raw(uint8_t out[32]) {
    uint32_t i, n = g_raw_n;
    for (i = 0UL; i < n; ++i) out[i] = g_raw_tail[i];
    return n;
}
void mc02_hi91_get_scan(uint16_t *tog_mask, uint16_t *lvl_mask) {
    if (tog_mask) *tog_mask = g_scan_tog;
    if (lvl_mask) *lvl_mask = g_scan_lvl;
}
