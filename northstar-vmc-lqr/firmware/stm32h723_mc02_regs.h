#ifndef NORTHSTAR_STM32H723_MC02_REGS_H_
#define NORTHSTAR_STM32H723_MC02_REGS_H_

#include <stdint.h>

/*
 * Freestanding register map for DM-MC02-H7 (STM32H723VGT6)
 * Derived strictly from ST RM0468 & DM-MC-Board02 V1.1 schematic.
 */

#define NS_REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* Cortex-M7 System Control Block & SysTick */
#define SCB_ICSR_REG          NS_REG32(0xE000ED04UL)
#define SCB_VTOR_REG          NS_REG32(0xE000ED08UL)
#define SCB_AIRCR_REG         NS_REG32(0xE000ED0CUL)
#define SCB_SHPR3_REG         NS_REG32(0xE000ED20UL)
#define SCB_CPACR_REG         NS_REG32(0xE000ED88UL)

#define SYST_CSR_REG          NS_REG32(0xE000E010UL)
#define SYST_RVR_REG          NS_REG32(0xE000E014UL)
#define SYST_CVR_REG          NS_REG32(0xE000E018UL)

/* DBGMCU */
#define DBGMCU_IDCODE_REG     NS_REG32(0x5C001000UL)

/* RCC (0x58024400) */
#define RCC_BASE_ADDR         0x58024400UL
#define RCC_CR_REG            NS_REG32(RCC_BASE_ADDR + 0x000UL)
#define RCC_D2CCIP1R_REG      NS_REG32(RCC_BASE_ADDR + 0x050UL)
#define RCC_D2CCIP2R_REG      NS_REG32(RCC_BASE_ADDR + 0x054UL)
#define RCC_AHB4ENR_REG       NS_REG32(RCC_BASE_ADDR + 0x0E0UL)
#define RCC_APB1HENR_REG      NS_REG32(RCC_BASE_ADDR + 0x0ECUL)
#define RCC_APB2ENR_REG       NS_REG32(RCC_BASE_ADDR + 0x0F0UL)

#define RCC_CR_HSEON          (1UL << 16)
#define RCC_CR_HSERDY         (1UL << 17)

#define RCC_AHB4ENR_GPIOAEN   (1UL << 0)
#define RCC_AHB4ENR_GPIOCEN   (1UL << 2)
#define RCC_AHB4ENR_GPIODEN   (1UL << 3)
#define RCC_AHB4ENR_GPIOHEN   (1UL << 7)

#define RCC_APB1HENR_FDCANEN  (1UL << 8)
#define RCC_APB2ENR_USART1EN  (1UL << 4)

/* GPIO Ports (0x58020000 + 0x400 * port) */
typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFRL;
    volatile uint32_t AFRH;
} ns_gpio_regs_t;

#define GPIOA_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58020000UL)
#define GPIOC_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58020800UL)
#define GPIOD_REGS ((ns_gpio_regs_t *)(uintptr_t)0x58020C00UL)

/* USART1 (0x40011000) - PA9 TX (AF7), 115200 8N1 to Horco RX */
#define USART1_BASE_ADDR      0x40011000UL
#define USART1_CR1_REG        NS_REG32(USART1_BASE_ADDR + 0x00UL)
#define USART1_CR2_REG        NS_REG32(USART1_BASE_ADDR + 0x04UL)
#define USART1_CR3_REG        NS_REG32(USART1_BASE_ADDR + 0x08UL)
#define USART1_BRR_REG        NS_REG32(USART1_BASE_ADDR + 0x0CUL)
#define USART1_ISR_REG        NS_REG32(USART1_BASE_ADDR + 0x1CUL)
#define USART1_TDR_REG        NS_REG32(USART1_BASE_ADDR + 0x28UL)

#define USART_CR1_UE          (1UL << 0)
#define USART_CR1_TE          (1UL << 3)
#define USART_ISR_TXE_TXFNF   (1UL << 7)

/* FDCAN1 / FDCAN2 / FDCAN3 & Message RAM (RM0468 Section 60.4) */
#define FDCAN1_BASE_ADDR      0x4000A000UL
#define FDCAN2_BASE_ADDR      0x4000A400UL
#define SRAMCAN_BASE_ADDR     0x4000AC00UL
#define SRAMCAN_SIZE_BYTES    0x00002800UL /* 10 KiB = 2560 words */
#define FDCAN3_BASE_ADDR      0x4000D400UL

#define FDCAN_CCCR(base)      NS_REG32((base) + 0x018UL)
#define FDCAN_NBTP(base)      NS_REG32((base) + 0x01CUL)
#define FDCAN_ECR(base)       NS_REG32((base) + 0x040UL)
#define FDCAN_PSR(base)       NS_REG32((base) + 0x044UL)
#define FDCAN_IR(base)        NS_REG32((base) + 0x050UL)
#define FDCAN_GFC(base)       NS_REG32((base) + 0x080UL)
#define FDCAN_SIDFC(base)     NS_REG32((base) + 0x084UL)
#define FDCAN_XIDFC(base)     NS_REG32((base) + 0x088UL)
#define FDCAN_RXF0C(base)     NS_REG32((base) + 0x0A0UL)
#define FDCAN_RXF0S(base)     NS_REG32((base) + 0x0A4UL)
#define FDCAN_RXF0A(base)     NS_REG32((base) + 0x0A8UL)
#define FDCAN_RXESC(base)     NS_REG32((base) + 0x0BCUL)
#define FDCAN_TXBC(base)      NS_REG32((base) + 0x0C0UL)
#define FDCAN_TXFQS(base)     NS_REG32((base) + 0x0C4UL)
#define FDCAN_TXESC(base)     NS_REG32((base) + 0x0C8UL)
#define FDCAN_TXBRP(base)     NS_REG32((base) + 0x0CCUL)
#define FDCAN_TXBAR(base)     NS_REG32((base) + 0x0D0UL)
#define FDCAN_TXBCR(base)     NS_REG32((base) + 0x0D4UL)

#define FDCAN_CCCR_INIT       (1UL << 0)
#define FDCAN_CCCR_CCE        (1UL << 1)
#define FDCAN_CCCR_MON        (1UL << 5) /* Bus Monitoring Mode (Listen-Only) */
#define FDCAN_CCCR_FDOE       (1UL << 8)
#define FDCAN_CCCR_BRSE       (1UL << 9)

#define FDCAN_IR_RF0L         (1UL << 3) /* Rx FIFO 0 message lost */

/* Embedded Flash Image Header (placed in .ns_image_header right after vector table) */
#define NS_IMAGE_HEADER_MAGIC 0x3730534EUL /* "NS07" little-endian */

typedef struct {
    uint32_t magic;
    uint32_t header_version;
    uint32_t stage_code;         /* 7 = Stage 07 silent read-only diag */
    uint32_t flags;              /* bit0=listen_only, bit1=tx_pin_disconnected, bit2=power_locked */
    uint32_t flash_base_addr;    /* 0x08000000 */
    uint32_t max_sector_bytes;   /* 131072 (128 KiB Sector 0) */
    char     project_tag[24];    /* "northstar-fw-s07" */
    char     baseline_sha[44];   /* "05f30ddd248a271844e396d58f095fdb9ddd017e" */
} ns_image_header_t;

/* Board status flags reported in SWD mailbox at 0x24000000 */
enum {
    NS_BOARD_OK_SILENT_READY   = (1UL << 0),
    NS_BOARD_PC15_5V_HIGH      = (1UL << 1),
    NS_BOARD_PC13_PC14_OFF     = (1UL << 2),
    NS_BOARD_CAN1_LISTEN_ONLY  = (1UL << 3),
    NS_BOARD_CAN1_TX_PIN_INPUT = (1UL << 4),
    NS_BOARD_HSE_24MHZ_READY   = (1UL << 5),
    NS_BOARD_ERR_HSE_TIMEOUT   = (1UL << 16),
    NS_BOARD_ERR_FDCAN_INIT    = (1UL << 17),
    NS_BOARD_ERR_HARD_FAULT    = (1UL << 31)
};

#define NS_SWD_MAILBOX_MAGIC 0x4D44534EUL /* "NSDM" */

typedef struct {
    uint32_t can_id;
    uint32_t valid_frames;
    uint32_t param_frames;
    uint32_t bad_frames;
    uint32_t last_rx_ms;
    uint32_t age_ms;
    uint8_t  timeliness;
    uint8_t  quality;
    uint8_t  dm_state_code;
    int8_t   temp_primary_c;
    uint8_t  last_raw[8];
    float    primary_pos_or_angle_deg;
    float    primary_vel_or_rpm;
    float    primary_torque_or_curr;
    float    candidate_320_sw_deg; /* Read-only preview only; active config stays null */
} ns_swd_channel_slot_t;

typedef struct {
    uint32_t              magic;
    uint32_t              struct_bytes;
    uint32_t              board_flags;
    uint32_t              uptime_ms;
    uint32_t              fdcan1_cccr;
    uint32_t              fdcan1_psr;
    uint32_t              fdcan1_ecr;
    uint32_t              fdcan1_txbrp;
    uint32_t              gpiod_moder_low;
    uint32_t              gpiod_pupdr_low;
    uint32_t              rx_fifo_overruns;
    uint32_t              power_gate_allow; /* Always 0 in Stage 07 */
    uint32_t              power_gate_block_mask;
    uint32_t              total_frames;
    uint32_t              total_valid_frames;
    uint32_t              total_bad_frames;
    ns_swd_channel_slot_t channels[6];
} ns_swd_mailbox_t;

extern volatile ns_swd_mailbox_t g_ns_swd_mailbox;
extern volatile uint32_t g_ns_systick_ms;

void ns_board_force_safe_io(void);

#endif /* NORTHSTAR_STM32H723_MC02_REGS_H_ */
