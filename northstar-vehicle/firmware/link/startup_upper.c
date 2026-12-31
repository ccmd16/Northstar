#include "stm32h723_mc02_regs.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void SysTick_Handler(void);

static void stop(void) {
    for (;;)
        __asm volatile("wfi");
}

void Reset_Handler(void) {
    SCB_VTOR_REG = 0x08000000u;
    SCB_CPACR_REG |= 15u << 20;
    __asm volatile("dsb");
    __asm volatile("isb");
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata; ++dst)
        *dst = *src++;
    for (uint32_t *dst = &_sbss; dst < &_ebss; ++dst)
        *dst = 0;
    (void)main();
    stop();
}

typedef void (*vector)(void);
__attribute__((section(".isr_vector"), used)) const vector vectors[180] = {
    (vector)(uintptr_t)&_estack, Reset_Handler, [2 ... 14] = stop, SysTick_Handler, [16 ... 179] = stop
};
