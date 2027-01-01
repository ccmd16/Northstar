#include "mc02_rs485_rt.h"
#include "stm32h723_mc02_regs.h"

#include <string.h>

#define APB1LENR_REG      NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define APB1LENR_USART2EN (1UL << 17)
#define U2(off)           NS_REG32(0x40004400UL + (off))
#define U2_CR1            U2(0x00UL)
#define U2_CR3            U2(0x08UL)
#define U2_BRR            U2(0x0CUL)
#define U2_RQR            U2(0x18UL)
#define U2_ISR            U2(0x1CUL)
#define U2_ICR            U2(0x20UL)
#define U2_RDR            U2(0x24UL)
#define U2_TDR            U2(0x28UL)

#define U2_CR1_UE         (1UL << 0)
#define U2_CR1_RE         (1UL << 2)
#define U2_CR1_TE         (1UL << 3)
#define U2_CR1_RXNEIE     (1UL << 5)
#define U2_CR1_TXEIE      (1UL << 7)
#define U2_CR1_FIFOEN     (1UL << 29)
#define U2_CR3_DEM        (1UL << 14)

#define U2_ISR_RXNE       (1UL << 5)
#define U2_ISR_TXE        (1UL << 7)
#define U2_ISR_ERRORS     0x0FUL

#define U2_IRQ            38U /* STM32H723 USART2_IRQn */
#define NVIC_ISER1_REG    NS_REG32(0xE000E104UL) /* IRQs 32..63; 38 -> bit 6 */
#define NVIC_IPR(n)       (*(volatile uint8_t *)(uintptr_t)(0xE000E400UL + (n)))

#define RS485_RX_MASK     127U
#define RS485_TX_MASK     63U

static volatile uint8_t  g_rx_ring[RS485_RX_MASK + 1U];
static volatile uint8_t  g_rx_head = 0U;
static volatile uint8_t  g_rx_tail = 0U;

static volatile uint8_t  g_tx_ring[RS485_TX_MASK + 1U];
static volatile uint8_t  g_tx_head = 0U;
static volatile uint8_t  g_tx_tail = 0U;

static ns_rs485_parser_t    g_parser;
static ns_rs485_slave_msg_t g_slave_latest;
static uint32_t             g_slave_last_ms = 0UL;
static bool                 g_slave_seen    = false;
static volatile uint32_t    g_hw_rx_err     = 0UL;

static uint32_t rs485_irq_save(void) {
    uint32_t pm;
    __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(pm) :: "memory");
    return pm;
}

static void rs485_irq_restore(uint32_t pm) {
    __asm volatile("msr primask, %0" :: "r"(pm) : "memory");
}

void USART2_IRQHandler(void) {
    uint32_t isr = U2_ISR;
    if ((isr & U2_ISR_ERRORS) != 0UL) {
        U2_ICR = U2_ISR_ERRORS;
        g_hw_rx_err++;
    }
    while ((U2_ISR & U2_ISR_RXNE) != 0UL) {
        uint8_t b = (uint8_t)(U2_RDR & 0xFFUL);
        uint8_t next = (uint8_t)((g_rx_head + 1U) & RS485_RX_MASK);
        if (next != g_rx_tail) {
            g_rx_ring[g_rx_head] = b;
            g_rx_head = next;
        } else {
            g_hw_rx_err++;
        }
    }
    if ((U2_CR1 & U2_CR1_TXEIE) != 0UL) {
        while (g_tx_tail != g_tx_head && ((U2_ISR & U2_ISR_TXE) != 0UL)) {
            U2_TDR = g_tx_ring[g_tx_tail];
            g_tx_tail = (uint8_t)((g_tx_tail + 1U) & RS485_TX_MASK);
        }
        if (g_tx_tail == g_tx_head) {
            U2_CR1 &= ~U2_CR1_TXEIE;
        }
    }
}

void mc02_rs485_rt_init(void) {
    ns_rs485_parser_init(&g_parser);
    memset(&g_slave_latest, 0, sizeof(g_slave_latest));
    g_slave_last_ms = 0UL;
    g_slave_seen    = false;
    g_rx_head = g_rx_tail = 0U;
    g_tx_head = g_tx_tail = 0U;
    g_hw_rx_err = 0UL;

    /* USART2 shares RCC_D2CCIP2R[2:0] = 3 (64 MHz HSI) configured by ns_uart7_init() */
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIODEN;
    (void)RCC_AHB4ENR_REG;
    APB1LENR_REG |= APB1LENR_USART2EN;
    (void)APB1LENR_REG;

    /* PD4 = USART2_DE (AF7), PD5 = USART2_TX (AF7), PD6 = USART2_RX (AF7) */
    GPIOD_REGS->AFRL    = (GPIOD_REGS->AFRL    & ~0x0FFF0000UL) | 0x07770000UL;
    GPIOD_REGS->PUPDR   = (GPIOD_REGS->PUPDR   & ~0x00003F00UL) | 0x00001600UL;
    GPIOD_REGS->OSPEEDR = (GPIOD_REGS->OSPEEDR & ~0x00003F00UL) | 0x00002A00UL;
    GPIOD_REGS->MODER   = (GPIOD_REGS->MODER   & ~0x00003F00UL) | 0x00002A00UL;

    U2_CR1 = 0UL;
    U2_BRR = 69UL; /* 64 MHz / 921600 = 69.44 */
    U2_CR3 = U2_CR3_DEM; /* Hardware RS485 DE auto-direction, active high */
    U2_ICR = 0xFFFFFFFFUL;
    U2_CR1 = U2_CR1_FIFOEN | U2_CR1_RXNEIE | U2_CR1_TE | U2_CR1_RE |
             (2UL << 21U) | (2UL << 16U) | U2_CR1_UE;

    NVIC_IPR(U2_IRQ) = 0x40U; /* Preempts SysTick (0xC0) & PendSV (0xE0) */
    NVIC_ISER1_REG   = (1UL << (U2_IRQ - 32U));
}

void mc02_rs485_rt_poll(uint32_t now_ms) {
    ns_rs485_slave_msg_t msg;
    while (g_rx_tail != g_rx_head) {
        uint8_t b = g_rx_ring[g_rx_tail];
        g_rx_tail = (uint8_t)((g_rx_tail + 1U) & RS485_RX_MASK);
        if (ns_rs485_parser_feed(&g_parser, b, now_ms, NULL, &msg) == NS_RS485_TYPE_SLAVE) {
            g_slave_latest  = msg;
            g_slave_last_ms = now_ms;
            g_slave_seen    = true;
        }
    }
}

bool mc02_rs485_rt_send_master(const ns_rs485_master_msg_t *msg) {
    uint8_t wire[NS_RS485_MASTER_SIZE];
    uint32_t pm;
    unsigned i;

    if (msg == NULL) return false;
    ns_rs485_encode_master(msg, wire);

    pm = rs485_irq_save();
    /* Do not interleave a new frame if previous TX is still draining */
    if (g_tx_tail != g_tx_head) {
        rs485_irq_restore(pm);
        return false;
    }
    for (i = 0U; i < NS_RS485_MASTER_SIZE; ++i) {
        g_tx_ring[g_tx_head] = wire[i];
        g_tx_head = (uint8_t)((g_tx_head + 1U) & RS485_TX_MASK);
    }
    while (g_tx_tail != g_tx_head && ((U2_ISR & U2_ISR_TXE) != 0UL)) {
        U2_TDR = g_tx_ring[g_tx_tail];
        g_tx_tail = (uint8_t)((g_tx_tail + 1U) & RS485_TX_MASK);
    }
    if (g_tx_tail != g_tx_head) {
        U2_CR1 |= U2_CR1_TXEIE;
    }
    rs485_irq_restore(pm);
    return true;
}

bool mc02_rs485_rt_is_online(uint32_t now_ms) {
    return g_slave_seen && ((now_ms - g_slave_last_ms) < NS_RS485_LINK_TIMEOUT_MS);
}

const ns_rs485_slave_msg_t *mc02_rs485_rt_latest_slave(void) {
    return &g_slave_latest;
}

uint32_t mc02_rs485_rt_rx_ok(void) {
    return g_parser.rx_ok_count;
}

uint32_t mc02_rs485_rt_rx_err(void) {
    return g_parser.rx_crc_err + g_parser.rx_bad_frame + g_hw_rx_err;
}
