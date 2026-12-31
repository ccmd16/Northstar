#include "mc02_hi91_rx.h"
#include "stm32h723_mc02_regs.h"

/* STM32H723 USART10 shares USART1's 64 MHz HSI kernel selection.
 * UART10 on the MC02 connector: PE2 = RX AF4. Leave PE3 (TX) untouched. */
#define GPIOE          ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define U10(off)       NS_REG32(0x40011C00UL + (off))
#define U10_CR1        U10(0x00UL)
#define U10_CR3        U10(0x08UL)
#define U10_BRR        U10(0x0CUL)
#define U10_ISR        U10(0x1CUL)
#define U10_ICR        U10(0x20UL)
#define U10_RDR        U10(0x24UL)
#define U10_RX_READY   (1UL << 5)
#define U10_RX_ERRORS  0x0FUL
#define U10_IDLE       (1UL << 4)
#define U10_IRQ        156U
#define NVIC_ISER(n)   NS_REG32(0xE000E100UL + 4UL * ((n) / 32U))
#define NVIC_IPR(n)    (*(volatile uint8_t *)(uintptr_t)(0xE000E400UL + (n)))

extern volatile uint32_t g_ns_systick_ms;
enum { RING_MASK = 255U };
typedef struct { uint32_t ms; uint8_t byte; } rx_item_t;
static volatile rx_item_t ring[RING_MASK + 1U];
static volatile uint32_t head, tail, errors, bytes;
static ns_hi91_t imu;

void mc02_hi91_init(void) {
    RCC_AHB4ENR_REG |= 1UL << 4;
    RCC_APB2ENR_REG |= 1UL << 7;
    (void)RCC_APB2ENR_REG;
    GPIOE->AFRL  = (GPIOE->AFRL  & ~(15UL << 8)) | (4UL << 8);
    GPIOE->PUPDR = (GPIOE->PUPDR & ~(3UL << 4))  | (1UL << 4);
    GPIOE->MODER = (GPIOE->MODER & ~(3UL << 4))  | (2UL << 4);
    U10_CR1 = 0;
    U10_BRR = 556UL; /* 115200 8N1 */
    /* RX FIFO quarter full or end of burst. Never wait for a byte. */
    U10_CR3 = (1UL << 28) | (1UL << 25) | 1UL; /* RXFTIE, RXFTCFG=1, EIE */
    U10_ICR = U10_RX_ERRORS | U10_IDLE;
    NVIC_IPR(U10_IRQ) = 0xE0U; /* below SysTick */
    NVIC_ISER(U10_IRQ) = 1UL << (U10_IRQ % 32U);
    U10_CR1 = (1UL << 29) | (1UL << 4) | (1UL << 2) | 1UL; /* FIFO, IDLEIE, RE, UE */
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

void mc02_hi91_poll(void) {
    static uint32_t seen;
    /* The ISR is the sole producer. Only this foreground task touches imu. */
    for (unsigned i = 0; i < 24U; ++i) {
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
        ns_hi91_feed(&imu, item.byte, item.ms);
    }
}

const ns_hi91_t *mc02_hi91_latest(void) { return &imu; }
uint32_t mc02_hi91_errors(void) { return errors; }
uint32_t mc02_hi91_bytes(void) { return bytes; }
