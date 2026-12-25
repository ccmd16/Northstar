/*
 * Northstar Stage 07 Silent Read-Only Firmware Linker Script
 * Target: DM-MC02-H7 (STM32H723VGT6, Cortex-M7, DP-FPU)
 *
 * CRITICAL FLASH CONSTRAINT (build-and-flash.md):
 *   Application image MUST reside strictly inside Flash Bank 1 Sector 0
 *   [0x08000000, 0x0801FFFF] (128 KiB = 131072 bytes).
 *   Sectors 1..7 (including calibration / historical partitions) are NEVER touched.
 */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH_SECTOR0 (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    AXI_SRAM      (rwx) : ORIGIN = 0x24000000, LENGTH = 128K
}

_estack = ORIGIN(AXI_SRAM) + LENGTH(AXI_SRAM); /* 0x24020000 */
_min_stack_size = 0x4000;                      /* 16 KiB stack */

SECTIONS
{
    .isr_vector ORIGIN(FLASH_SECTOR0) :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH_SECTOR0

    .ns_image_header :
    {
        . = ALIGN(16);
        KEEP(*(.ns_image_header))
        . = ALIGN(16);
    } > FLASH_SECTOR0

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.glue_7)
        *(.glue_7t)
        *(.eh_frame)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } > FLASH_SECTOR0

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH_SECTOR0

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH_SECTOR0

    .ARM :
    {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH_SECTOR0

    /* Fixed-address SWD read-only telemetry mailbox at 0x24000000 */
    .ns_swd_mailbox ORIGIN(AXI_SRAM) (NOLOAD) :
    {
        . = ALIGN(32);
        _sswd_mailbox = .;
        KEEP(*(.ns_swd_mailbox))
        . = ALIGN(32);
        _eswd_mailbox = .;
    } > AXI_SRAM

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > AXI_SRAM AT > FLASH_SECTOR0

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } > AXI_SRAM

    ._user_stack (NOLOAD) :
    {
        . = ALIGN(8);
        . = . + _min_stack_size;
        . = ALIGN(8);
    } > AXI_SRAM
}

ASSERT((LOADADDR(.data) + SIZEOF(.data) - ORIGIN(FLASH_SECTOR0)) <= 131072,
       "ERROR: Firmware image exceeds 128 KiB Flash Sector 0 limit!")
