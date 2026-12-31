#include "mc02_link.h"
#include "stm32h723_mc02_regs.h"

#define APB1L NS_REG32(RCC_BASE_ADDR + 0xe8u)
#define U2(off) NS_REG32(0x40004400u + (off))

enum {
    EN = 1u, RE = 1u << 2, TE = 1u << 3, FIFO = 1u << 29, AUTO_DE = 1u << 14,
    RX_READY = 1u << 5, TX_DONE = 1u << 6, TX_EMPTY = 1u << 23,
    RX_ERRORS = 0x0fu, RX_FLUSH = 1u << 3
};

bool mc02_link_open(void) {
    /* D2CCIP2R[2:0] is shared with UART7 (CRSF). The caller must already
     * have selected 64 MHz HSI. Never retime a live receiver here. */
    if ((RCC_D2CCIP2R_REG & 7u) != 3u || (APB1L & (1u << 17)))
        return false;
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIODEN;
    (void)RCC_AHB4ENR_REG;
    ns_gpio_regs_t *g = GPIOD_REGS;
    if ((g->MODER & 0x3f00u) != 0x3f00u)
        return false;
    APB1L |= 1u << 17;
    (void)APB1L;
    if (U2(0) || U2(4) || U2(8) || U2(0x2c)) {
        APB1L &= ~(1u << 17);
        return false;
    }
    /* MC02 P4, USART2: PD4 DE (active high), PD5 TX, PD6 RX. */
    U2(0x0c) = 69u; /* 64 MHz / 921600 rounded to nearest integer */
    U2(8) = AUTO_DE;
    U2(0) = FIFO | TE | RE | (2u << 21) | (2u << 16);
    g->AFRL = (g->AFRL & ~0x0fff0000u) | 0x07770000u;
    g->PUPDR = (g->PUPDR & ~0x3f00u) | 0x1600u;
    g->OSPEEDR = (g->OSPEEDR & ~0x0f00u) | 0x0a00u;
    g->MODER = (g->MODER & ~0x3f00u) | 0x2a00u;
    U2(0) |= EN;
    return true;
}

bool mc02_link_send(const uint8_t bytes[NSL_SIZE]) {
    _Static_assert(NSL_SIZE <= 16, "TX FIFO capacity");
    if ((U2(0x1c) & (TX_DONE | TX_EMPTY)) != (TX_DONE | TX_EMPTY))
        return false;
    for (unsigned i = 0; i < NSL_SIZE; i++)
        U2(0x28) = bytes[i];
    return true;
}

int mc02_link_read(uint8_t *b) {
    uint32_t flags = U2(0x1c);
    if (flags & RX_ERRORS) {
        U2(0x18) = RX_FLUSH;
        U2(0x20) = RX_ERRORS;
        return -1;
    }
    if (!(flags & RX_READY))
        return 0;
    *b = (uint8_t)U2(0x24);
    return 1;
}
