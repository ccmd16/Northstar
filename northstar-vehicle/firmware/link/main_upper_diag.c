#include "mc02_link.h"
#include "northstar/ns_upper_diag.h"
#include "stm32h723_mc02_regs.h"
#include <string.h>

#define GPIOB_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58020400u)
#define CAN_TXBTO(b) NS_REG32((b) + 0xd8u)

enum {
    FIFO_COUNT = 32, TX_COUNT = 4, BUS_SPAN = 1024, SLOT = 16,
    TX_START = FIFO_COUNT * SLOT, NO_RETRY = 1u << 6,
    RX_LOST = 1u << 3, CAN_ERRORS = 0x3fc20000u | RX_LOST
};
_Static_assert(NSL_BUSES * BUS_SPAN <= SRAMCAN_SIZE_BYTES, "FDCAN RAM");
_Static_assert(TX_START + TX_COUNT * SLOT <= BUS_SPAN, "FDCAN bus overlap");

static const uint32_t bases[] = {FDCAN1_BASE_ADDR, FDCAN2_BASE_ADDR, FDCAN3_BASE_ADDR};
static volatile uint32_t ms;
static nsl_upper upper;
static bool can_ready;
static uint8_t bus_errors;

void SysTick_Handler(void) {
    ++ms;
}

static uint32_t now(void *ctx) {
    (void)ctx;
    return ms;
}

static void can_pin(ns_gpio_regs_t *g, unsigned pin, unsigned af) {
    volatile uint32_t *afr = pin < 8 ? &g->AFRL : &g->AFRH;
    unsigned shift = (pin % 8) * 4;
    *afr = (*afr & ~(15u << shift)) | (af << shift);
    shift = pin * 2;
    g->PUPDR = (g->PUPDR & ~(3u << shift)) | (1u << shift);
    g->OSPEEDR = (g->OSPEEDR & ~(3u << shift)) | (2u << shift);
    g->MODER = (g->MODER & ~(3u << shift)) | (2u << shift);
}

static bool can_init(void) {
    RCC_CR_REG |= RCC_CR_HSEON;
    uint32_t start = ms;
    while (!(RCC_CR_REG & RCC_CR_HSERDY))
        if (ms - start >= 100)
            return false;
    RCC_D2CCIP1R_REG &= ~(3u << 28); /* HSE 24 MHz */
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;
    RCC_AHB4ENR_REG |= (1u << 1) | RCC_AHB4ENR_GPIODEN;
    (void)RCC_AHB4ENR_REG;
    can_pin(GPIOD_REGS, 0, 9);
    can_pin(GPIOD_REGS, 1, 9);
    can_pin(GPIOB_REGS, 5, 9);
    can_pin(GPIOB_REGS, 6, 9);
    can_pin(GPIOD_REGS, 12, 5);
    can_pin(GPIOD_REGS, 13, 5);
    for (unsigned i = 0; i < NSL_BUSES; ++i) {
        uint32_t b = bases[i], offset = BUS_SPAN * i;
        if (!(FDCAN_CCCR(b) & FDCAN_CCCR_INIT))
            return false;
        FDCAN_CCCR(b) = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
        FDCAN_CCCR(b) |= NO_RETRY;
        FDCAN_NBTP(b) = (3u << 25) | (18u << 8) | 3u;
        FDCAN_GFC(b) = 0x0bu; /* FIFO0 for standard data only */
        FDCAN_SIDFC(b) = 0;
        FDCAN_XIDFC(b) = 0;
        FDCAN_RXESC(b) = 0;
        FDCAN_TXESC(b) = 0;
        FDCAN_RXF0C(b) = (FIFO_COUNT << 16) | offset;
        FDCAN_TXBC(b) = (TX_COUNT << 24) | (offset + TX_START);
        FDCAN_CCCR(b) = NO_RETRY;
        start = ms;
        while (FDCAN_CCCR(b) & FDCAN_CCCR_INIT)
            if (ms - start >= 10)
                return false;
        if (FDCAN_CCCR(b) != NO_RETRY || FDCAN_NBTP(b) != 0x06001203u ||
            FDCAN_RXF0C(b) != ((FIFO_COUNT << 16) | offset) ||
            FDCAN_TXBC(b) != ((TX_COUNT << 24) | (offset + TX_START)))
            return false;
    }
    return true;
}

typedef struct {
    unsigned bus;
    const nsl_can *query;
    nsl_can *answer;
    bool found, conflict;
} window;

static void drain(window *w) {
    if (!can_ready)
        return;
    for (unsigned i = 0; i < NSL_BUSES; i++) {
        uint32_t b = bases[i];
        uint32_t errors = FDCAN_IR(b) & CAN_ERRORS;
        if (errors) {
            FDCAN_IR(b) = errors;
            bus_errors |= (uint8_t)(1u << i);
            upper.prepared = false;
        }
        for (unsigned n = 0; n < FIFO_COUNT; n++) {
            uint32_t stat = FDCAN_RXF0S(b);
            if (!(stat & 127u))
                break;
            uint32_t idx = (stat >> 8) & 63u;
            if (idx >= FIFO_COUNT) {
                bus_errors |= (uint8_t)(1u << i);
                break;
            }
            uint32_t addr = SRAMCAN_BASE_ADDR + BUS_SPAN * i + SLOT * idx;
            uint32_t h = NS_REG32(addr), d = NS_REG32(addr + 4);
            uint32_t lo = NS_REG32(addr + 8), hi = NS_REG32(addr + 12);
            FDCAN_RXF0A(b) = idx;
            if ((h & 0x60000000u) || (d & 0x00200000u) || ((d >> 16) & 15) > 8) {
                bus_errors |= (uint8_t)(1u << i);
                continue;
            }
            nsl_can f = {.id = (h >> 18) & 2047, .dlc = (d >> 16) & 15};
            memcpy(f.bytes, &lo, 4);
            memcpy(f.bytes + 4, &hi, 4);
            nsl_observe(&upper, (uint8_t)(i + 1), &f, ms);
            if (w && w->bus == i + 1 && nsl_matches(w->query, &f)) {
                /* DJI IDs 0x201/202 can elicit extra status from DM IDs 1/2.
                 * Never treat multiple register responses as one device. */
                if (w->found && (w->query->bytes[2] != 0xcc || f.id != w->answer->id ||
                                 f.bytes[0] != w->answer->bytes[0]))
                    w->conflict = true;
                *w->answer = f;
                w->found = true;
            }
        }
    }
}

static void service_wait(void *ctx, uint32_t delay) {
    (void)ctx;
    uint32_t start = ms;
    while (ms - start < delay)
        drain(NULL);
}

static nsl_status exchange(void *ctx, uint8_t bus, const nsl_can *tx, nsl_can *rx) {
    (void)ctx;
    if (!can_ready || bus < 1 || bus > NSL_BUSES || !nsl_allowed(tx))
        return NSL_BUS_ERROR;
    unsigned i = bus - 1;
    uint32_t b = bases[i];
    drain(NULL);
    uint32_t q = FDCAN_TXFQS(b);
    unsigned p = (q >> 16) & 31;
    if ((bus_errors & (1u << i)) || FDCAN_CCCR(b) != NO_RETRY ||
        (FDCAN_RXF0S(b) & 127u) || FDCAN_TXBRP(b) || (q & 63) != TX_COUNT || p >= TX_COUNT)
        return NSL_BUS_ERROR;
    if (upper.foreign_bus)
        return NSL_CONFLICT;
    if (bus_errors && (tx->bytes[2] == 0x55 || tx->bytes[2] == 0xaa))
        return NSL_BUS_ERROR;
    uint32_t addr = SRAMCAN_BASE_ADDR + BUS_SPAN * i + TX_START + SLOT * p;
    uint32_t lo, hi;
    memcpy(&lo, tx->bytes, 4);
    memcpy(&hi, tx->bytes + 4, 4);
    NS_REG32(addr) = 0x7ffu << 18;
    NS_REG32(addr + 4) = (uint32_t)tx->dlc << 16;
    NS_REG32(addr + 8) = lo;
    NS_REG32(addr + 12) = hi;
    __asm volatile("dsb" ::: "memory");
    if (NS_REG32(addr) != (0x7ffu << 18) || NS_REG32(addr + 4) != (uint32_t)tx->dlc << 16 ||
        NS_REG32(addr + 8) != lo || NS_REG32(addr + 12) != hi)
        return NSL_BUS_ERROR;
    window w = {.bus = bus, .query = tx, .answer = rx};
    uint32_t start = ms, bit = 1u << p;
    FDCAN_TXBAR(b) = bit;
    while (FDCAN_TXBRP(b) & bit) {
        drain(&w);
        if (ms - start >= 5) {
            FDCAN_TXBCR(b) = bit;
            return NSL_BUS_ERROR;
        }
    }
    if (!(CAN_TXBTO(b) & bit) || ((FDCAN_TXFQS(b) >> 16) & 31) != (p + 1) % TX_COUNT)
        return NSL_BUS_ERROR;
    start = ms;
    while (ms - start < (tx->bytes[2] == 0xaa ? 40u : 4u))
        drain(&w);
    drain(&w);
    if ((bus_errors & (1u << i)) || (FDCAN_IR(b) & CAN_ERRORS) || FDCAN_CCCR(b) != NO_RETRY)
        return NSL_BUS_ERROR;
    if (w.conflict || upper.foreign_bus)
        return NSL_CONFLICT;
    return w.found ? NSL_OK : NSL_NO_REPLY;
}

int main(void) {
    /* Standalone reset entry, HSI 64 MHz. No motor power gates, PWM or balance tasks. */
    SYST_RVR_REG = 64000u - 1;
    SYST_CVR_REG = 0;
    SYST_CSR_REG = 7;
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~7u) | 3u;
    if (!mc02_link_open())
        return 1;
    can_ready = can_init();
    nsl_parser parser = {0};
    nsl_io io = {.now = now, .wait_ms = service_wait, .exchange = exchange};
    for (;;) {
        drain(NULL);
        uint8_t byte;
        int received = mc02_link_read(&byte);
        if (received < 0)
            parser.used = 0;
        nsl_msg req, reply;
        if (received <= 0 || !nsl_feed(&parser, byte, ms, &req) || req.op & NSL_REPLY)
            continue;
        if (!can_ready || (req.bus >= 1 && req.bus <= NSL_BUSES &&
                           (bus_errors & (1u << (req.bus - 1))))) {
            upper.prepared = false;
            reply = (nsl_msg){.seq = req.seq, .bus = req.bus, .op = (uint8_t)(req.op | NSL_REPLY),
                              .status = NSL_BUS_ERROR, .data = {req.data[0]}};
        } else if (!nsl_handle(&upper, &io, &req, &reply)) {
            continue;
        }
        uint8_t bytes[NSL_SIZE];
        nsl_encode(&reply, bytes);
        service_wait(NULL, 2);
        (void)mc02_link_send(bytes);
    }
}
