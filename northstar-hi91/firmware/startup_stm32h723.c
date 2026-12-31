#include "stm32h723_mc02_regs.h"

#include <stddef.h>
#include <stdint.h>

/* Freestanding C11 memory primitives for -nostdlib bare-metal Cortex-M7 build */
void *memset(void *dst, int c, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    while (n-- > 0U) {
        *p++ = (uint8_t)c;
    }
    return dst;
}

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n-- > 0U) {
        *d++ = *s++;
    }
    return dst;
}

int memcmp(const void *s1, const void *s2, size_t n) {
    const uint8_t *a = (const uint8_t *)s1;
    const uint8_t *b = (const uint8_t *)s2;
    while (n-- > 0U) {
        if (*a != *b) {
            return (int)(*a) - (int)(*b);
        }
        ++a;
        ++b;
    }
    return 0;
}

#ifdef NS_GROUND_IMAGE
/* newlib's bare-metal math functions may set errno. */
int *__errno(void) {
    static int math_errno;
    return &math_errno;
}
#endif

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern uint32_t _sswd_mailbox;
extern uint32_t _eswd_mailbox;

int main(void);
void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);
void SysTick_Handler(void);
#ifdef NS_HI91_OBSERVER
void USART10_IRQHandler(void);
#endif

__attribute__((section(".ns_image_header"), used))
const ns_image_header_t g_ns_image_header = {
    .magic = NS_IMAGE_HEADER_MAGIC,
    .header_version = 1UL,
#ifdef NS_HI91_OBSERVER
    .stage_code = 7UL,
    .project_tag = "northstar-hi91-log",
#elif defined(NS_GROUND_IMAGE)
    .stage_code = 8UL,
    .project_tag = "northstar-ground-stay",
#else
    .stage_code = 7UL,
    .project_tag = "northstar-fw-s07",
#endif
#ifdef NS_HI91_OBSERVER
    .flags = 0UL, /* Active chassis firmware. Only the new sensor path is RX-only. */
#else
    .flags = 0x07UL, /* listen_only | tx_pin_disconnected | power_gate_locked */
#endif
    .flash_base_addr = 0x08000000UL,
    .max_sector_bytes = 131072UL,
    .baseline_sha = "05f30ddd248a271844e396d58f095fdb9ddd017e"
};

static void ns_enable_fpu_and_vtor(void) {
    SCB_VTOR_REG = 0x08000000UL;
    /* Enable CP10 and CP11 full access for Cortex-M7 DP-FPU */
    SCB_CPACR_REG |= (0xFUL << 20);
    __asm volatile("dsb");
    __asm volatile("isb");
}

void Reset_Handler(void) {
    uint32_t *src;
    uint32_t *dst;

    /* Immediately enforce safe power & CAN1 TX disconnection before C runtime init */
    ns_board_force_safe_io();
    ns_enable_fpu_and_vtor();

    src = &_sidata;
    dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0UL;
    }

    dst = &_sswd_mailbox;
    while (dst < &_eswd_mailbox) {
        *dst++ = 0UL;
    }

    (void)main();

    for (;;) {
        ns_board_force_safe_io();
        __asm volatile("wfi");
    }
}

static int g_ns_errno_val = 0;
int *__errno(void) {
    return &g_ns_errno_val;
}

void HardFault_Handler(void) {
    ns_board_force_safe_io();
#ifndef NS_GROUND_IMAGE
    g_ns_swd_mailbox.board_flags |= NS_BOARD_ERR_HARD_FAULT;
#endif
    for (;;) {
        __asm volatile("nop");
    }
}

void Default_Handler(void) {
    ns_board_force_safe_io();
    for (;;) {
        __asm volatile("nop");
    }
}

/* Cortex-M7 Exception + STM32H723 Peripheral Vector Table (16 core + 164 IRQ entries) */
typedef void (*ns_isr_fn_t)(void);

__attribute__((section(".isr_vector"), used))
const ns_isr_fn_t g_isr_vector[180] = {
    (ns_isr_fn_t)(uintptr_t)&_estack, /* 0: Initial Stack Pointer */
    Reset_Handler,                    /* 1: Reset */
    Default_Handler,                  /* 2: NMI */
    HardFault_Handler,                /* 3: HardFault */
    HardFault_Handler,                /* 4: MemManage */
    HardFault_Handler,                /* 5: BusFault */
    HardFault_Handler,                /* 6: UsageFault */
    0, 0, 0, 0,                       /* 7..10: Reserved */
    Default_Handler,                  /* 11: SVCall */
    Default_Handler,                  /* 12: DebugMon */
    0,                                /* 13: Reserved */
    Default_Handler,                  /* 14: PendSV */
    SysTick_Handler,                  /* 15: SysTick */
#ifdef NS_HI91_OBSERVER
    [16 ... 171] = Default_Handler,
    [16 + 156] = USART10_IRQHandler,
    [173 ... 179] = Default_Handler
#else
    [16 ... 179] = Default_Handler
#endif
};
