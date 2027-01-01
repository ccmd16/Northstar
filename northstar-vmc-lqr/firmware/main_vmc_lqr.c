#include "stm32h723_mc02_regs.h"

#include "northstar/ns_can_tx.h"
#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"
#include "northstar/ns_hi91_imu.h"
#include "northstar/ns_tf_log.h"
#include "northstar/ns_vmc_lqr.h"
#include "northstar/ns_rs485_rt.h"
#include "northstar/ns_gimbal_yaw.h"
#include "northstar/ns_feeder.h"
#include "mc02_hi91_rx.h"
#include "mc02_rs485_rt.h"
#include "mc02_tf_card.h"
#include "mc02_log_inputs.h"
#include "sd_spi.h"

#include <math.h>
#include <string.h>

/*
 * Northstar Stage-1 VMC + 6-State Coupled LQR Firmware (DM-MC02-H7 / STM32H723VGT6)
 *
 * Key upgrades over 4-state chassis firmware:
 *   1. Exact coaxial VMC kinematics & Jacobian J^T per leg (L0, theta0, F_N support est)
 *   2. Coupled 2x6 LQR [theta, dtheta, x, dx, phi, dphi]^T -> [Tw, Tp]^T with K(L0) fit
 *   3. Hip-assisted STAND_UP with positive rear pre-sweep (+6 deg) & <=0.45 m/s wheel guard
 *   4. Bilateral anti-split PD + Roll leveling force distribution + 2-state velocity KF
 *   5. STM32H7 Hardware Independent Watchdog (IWDG1, ~100 ms timeout) + CRSF LQ check
 */

#define NS_RXF0_ELEMENTS       64UL
#define NS_RXF0_WORDS_PER_EL    4UL
#define NS_TXBUF_OFFSET_WORDS 256UL
#define NS_TXBUF_COUNT         16UL
#define NS_TXBUF_WORDS_PER_EL   4UL

#define USART_CR1_RE           (1UL << 2)
#define USART_CR1_RXNEIE       (1UL << 5)
#define USART_CR1_FIFOEN       (1UL << 29)
#define USART_ISR_RXNE         (1UL << 5)
#define NVIC_ISER2_REG         NS_REG32(0xE000E108UL) /* IRQs 64..95; UART7=82 -> bit 18 */
#define USART1_RDR_REG         NS_REG32(USART1_BASE_ADDR + 0x24UL)

/* UART7 (PE7 AF7, 420000 8N1 ELRS CRSF RX) */
#define RCC_AHB4ENR_GPIOEEN    (1UL << 4)
#define RCC_APB1LENR_REG       NS_REG32(RCC_BASE_ADDR + 0x0E8UL)
#define RCC_APB1LENR_UART7EN   (1UL << 30)
#define GPIOE_REGS             ((ns_gpio_regs_t *)(uintptr_t)0x58021000UL)
#define UART7_BASE_ADDR        0x40007800UL
#define UART7_CR1_REG          NS_REG32(UART7_BASE_ADDR + 0x00UL)
#define UART7_BRR_REG          NS_REG32(UART7_BASE_ADDR + 0x0CUL)
#define UART7_ISR_REG          NS_REG32(UART7_BASE_ADDR + 0x1CUL)
#define UART7_ICR_REG          NS_REG32(UART7_BASE_ADDR + 0x20UL)
#define UART7_RDR_REG          NS_REG32(UART7_BASE_ADDR + 0x24UL)

/* STM32H723 IWDG1 (0x58004800) - ~100 ms hardware watchdog on LSI 32 kHz */
#define IWDG1_BASE_ADDR        0x58004800UL
#define IWDG1_KR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x00UL)
#define IWDG1_PR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x04UL)
#define IWDG1_RLR_REG          NS_REG32(IWDG1_BASE_ADDR + 0x08UL)
#define IWDG1_SR_REG           NS_REG32(IWDG1_BASE_ADDR + 0x0CUL)

extern bool ns_mc02_bmi088_init(void);
extern bool ns_mc02_bmi088_poll_vmc(uint64_t now_us, ns_vmc_imu_t *out, bool balancing);
extern double Mc02TakePitchCorrection(void);
extern void ns_mc02_bmi088_get_ids(uint8_t *acc_id, uint8_t *gyro_id);
extern void ns_mc02_bmi088_get_body_raw(double gyro_dps[3], double accel_g[3]);

__attribute__((section(".ns_swd_mailbox"), used))
volatile ns_swd_mailbox_t g_ns_swd_mailbox;

volatile uint32_t g_ns_systick_ms = 0UL;

static ns_vehicle_config_t g_cfg;
static ns_diag_context_t   g_diag;
static ns_vmc_params_t     g_params;
static ns_vmc_state_t      g_state;
static ns_vmc_imu_t        g_imu;
static ns_vmc_imu_t        g_bmi_imu;
static ns_vmc_imu_t        g_hi_imu;
static ns_hi91_imu_state_t g_hi_imu_st;
static ns_dual_imu_state_t g_dual_imu_st;
static bool                g_hip_enabled_sent[4];
static bool                g_user_force_stop = false;
static bool                g_ch11_low_seen = false;
static bool                g_s2_center_seen = false; /* Safety: ignore CH8 until centered once */
static bool                g_spin_low_seen = false;  /* Safety: ignore CH6/CH12 spin until low once */
static bool                g_fire_low_seen = false;  /* Safety: ignore CH10 shooter until low once */
static ns_gimbal_yaw_t     g_gimbal_yaw;
static ns_feeder_t         g_feeder;
static ns_crsf_gimbal_cmd_t g_gimbal_cmd;
static uint8_t             g_rs485_seq = 0U;

typedef struct {
    uint8_t  buf[64];
    uint8_t  idx;
    uint32_t last_byte_ms;
    uint32_t last_ch_ms;
    uint32_t last_link_ms;
    uint16_t ch[16];
    uint32_t rx_bytes;
    uint32_t ch_frames;
    uint8_t  lq;
    bool     valid;
    bool     link_seen;
} ns_crsf_rx_t;

static ns_crsf_rx_t g_rc;
static ns_tf_rc_t g_radio;
static ns_tf_power_t g_supply;
static ns_tf_wheel_t g_wheels[2];
static ns_tf_stop_t g_stop;
static bool g_stop_pending;
static uint16_t g_last_mv;
static uint16_t g_last_adc_n;

/* Interrupt-driven 256-byte UART7 RX ring buffer (prevents 16-byte FIFO ORE at 420 kbps!) */
static volatile uint8_t  g_u7_ring[256];
static volatile uint32_t g_u7_time[256];
static volatile uint8_t  g_u7_head = 0U;
static volatile uint8_t  g_u7_tail = 0U;
static volatile uint32_t g_u7_ore_cnt = 0UL;
static volatile uint32_t g_u7_drops;

void UART7_IRQHandler(void) {
    uint32_t isr = UART7_ISR_REG;
    if ((isr & 0x0FUL) != 0UL) {
        UART7_ICR_REG = 0x0FUL;
        g_u7_ore_cnt += 1UL;
    }
    while ((UART7_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t b = (uint8_t)(UART7_RDR_REG & 0xFFUL);
        uint8_t next = (uint8_t)(g_u7_head + 1U);
        if (next != g_u7_tail) {
            g_u7_ring[g_u7_head] = b;
            g_u7_time[g_u7_head] = g_ns_systick_ms;
            g_u7_head = next;
        } else {
            ++g_u7_drops;
        }
    }
}

/* Non-blocking USART1 TX ring buffer (2048 B, PRIMASK-safe for PendSV + main) */
static char              g_tx_ring[2048];
static volatile uint16_t g_tx_head = 0U;
static volatile uint16_t g_tx_tail = 0U;
static bool              g_cal_req = false;

static ns_tf_ring_t      g_tf_ring;
static volatile uint8_t  g_tf_cmd = 0U;
static volatile uint8_t  g_ctrl_mode_latest = 0U;
static volatile bool     g_ctrl_armed = false;
static volatile uint32_t g_next_ctrl_ms = 2UL;

/* 200-frame (10 s @ 20 Hz) RAM flight recorder (send 'd' on COM22 to dump) */
typedef struct {
    uint32_t t_ms;
    uint8_t  mode;
    int16_t  phi_d10;
    int16_t  th_d10;
    int16_t  l_mm;
    int16_t  v_mms;
    int16_t  tw_l_d10;
    int16_t  tp_l_d10;
    int16_t  f0_l_d10;
} ns_vmc_log_t;

#define NS_VMC_LOG_CAP 400U /* 4.0 s @ 100 Hz (Nyquist 50 Hz -> zero 8 Hz aliasing!) */
static ns_vmc_log_t g_log[NS_VMC_LOG_CAP];
static uint16_t     g_log_count = 0U;
static uint16_t     g_log_head = 0U;
static bool         g_log_active = false;
static uint16_t     g_dump_rem = 0U;
static uint16_t     g_dump_idx = 0U;

static uint32_t g_ctrl_last_log_ms = 0UL;
static uint32_t g_ctrl_next_bb_ms = 0UL;
static uint8_t  g_tf_div = 0U;
/* 只在控制中断内读写，日志采样成功后重新统计。 */
static uint8_t  canEvents;

void SysTick_Handler(void) {
    g_ns_systick_ms += 1UL;
    if (g_ctrl_armed && ((int32_t)(g_ns_systick_ms - g_next_ctrl_ms) >= 0)) {
        do {
            g_next_ctrl_ms += 2UL;
        } while ((int32_t)(g_ns_systick_ms - g_next_ctrl_ms) >= 0);
        SCB_ICSR_REG = (1UL << 28U); /* Trigger PendSV @ 500.0 Hz */
    }
}

void ns_board_force_safe_io(void) {
    uint32_t moder;
    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOAEN | (1UL << 1U) | RCC_AHB4ENR_GPIOCEN |
                        RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOHEN);
    (void)RCC_AHB4ENR_REG;
    /* Hardware-lock PB1 (TIM3_CH4 IMU 24V heater MOSFET Q9) permanently LOW = OFF! */
    ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)->BSRR = (1UL << (1U + 16U));
    ((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)->MODER =
        (((ns_gpio_regs_t *)(uintptr_t)0x58020400UL)->MODER & ~(3UL << 2U)) | (1UL << 2U);
    GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U)) | (1UL << 15U);
    moder = GPIOC_REGS->MODER;
    moder &= ~((3UL << 26U) | (3UL << 28U) | (3UL << 30U));
    moder |=  ((1UL << 26U) | (1UL << 28U) | (1UL << 30U));
    GPIOC_REGS->MODER = moder;
    GPIOA_REGS->MODER &= ~(3UL << 30U);
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~(3UL << 30U)) | (1UL << 30U);
}

static void ns_iwdg_init_100ms(void) {
    uint32_t guard = 500000UL;
    IWDG1_KR_REG  = 0x0000CCCCUL; /* Start IWDG1 */
    IWDG1_KR_REG  = 0x00005555UL; /* Enable register write */
    IWDG1_PR_REG  = 3UL;          /* /32 -> 32 kHz / 32 = 1 kHz */
    IWDG1_RLR_REG = 120UL;        /* ~120 ms timeout */
    while ((IWDG1_SR_REG != 0UL) && (guard > 0UL)) --guard;
    IWDG1_KR_REG  = 0x0000AAAAUL; /* Feed */
}

static void ns_iwdg_feed(void) {
    IWDG1_KR_REG = 0x0000AAAAUL;
}

static bool ns_fdcan1_init_normal_1mbps(void) {
    uint32_t timeout, i;
    volatile uint32_t *msg_ram = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    GPIOD_REGS->AFRL  = (GPIOD_REGS->AFRL  & ~0xFFUL) | 0x99UL;
    GPIOD_REGS->PUPDR = (GPIOD_REGS->PUPDR & ~0x0FUL) | 0x05UL;
    GPIOD_REGS->MODER = (GPIOD_REGS->MODER & ~0x0FUL) | 0x0AUL;

    RCC_CR_REG |= RCC_CR_HSEON;
    timeout = 2000000UL;
    while (((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) && (timeout > 0UL)) --timeout;
    if ((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) return false;

    RCC_D2CCIP1R_REG &= ~(3UL << 28U);
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;

    FDCAN_CCCR(FDCAN2_BASE_ADDR) |= FDCAN_CCCR_INIT;
    FDCAN_CCCR(FDCAN3_BASE_ADDR) |= FDCAN_CCCR_INIT;

    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_INIT;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) && (timeout > 0UL)) --timeout;
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_CCE;

    for (i = 0UL; i < (SRAMCAN_SIZE_BYTES / 4UL); ++i) msg_ram[i] = 0UL;

    FDCAN_NBTP(FDCAN1_BASE_ADDR)  = (3UL << 25U) | (0UL << 16U) | (18UL << 8U) | 3UL;
    FDCAN_GFC(FDCAN1_BASE_ADDR)   = 0UL;
    FDCAN_SIDFC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_XIDFC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_RXESC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_TXESC(FDCAN1_BASE_ADDR) = 0UL;
    FDCAN_RXF0C(FDCAN1_BASE_ADDR) = (NS_RXF0_ELEMENTS << 16U) | 0UL;
    FDCAN_TXBC(FDCAN1_BASE_ADDR)  = (NS_TXBUF_COUNT << 24U) | (NS_TXBUF_OFFSET_WORDS << 2U);

    FDCAN_CCCR(FDCAN1_BASE_ADDR) = 0UL;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) && (timeout > 0UL)) --timeout;
    return ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL);
}

static bool ns_fdcan1_tx_frame(const ns_can_frame_t *f) {
    uint32_t txfqs = FDCAN_TXFQS(FDCAN1_BASE_ADDR);
    uint32_t put_idx;
    volatile uint32_t *el;
    if ((txfqs & (1UL << 21U)) != 0UL) {
        canEvents |= f->can_id == 0x200U ? 1U : 2U;
        return false;
    }
    put_idx = (txfqs >> 16U) & 0x1FUL;
    el = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR +
         NS_TXBUF_OFFSET_WORDS + (put_idx * NS_TXBUF_WORDS_PER_EL);
    el[0] = ((f->can_id & 0x7FFUL) << 18U);
    el[1] = (((uint32_t)(f->dlc & 0x0FU)) << 16U);
    el[2] = ((uint32_t)f->data[0]) | ((uint32_t)f->data[1] << 8U) |
            ((uint32_t)f->data[2] << 16U) | ((uint32_t)f->data[3] << 24U);
    el[3] = ((uint32_t)f->data[4]) | ((uint32_t)f->data[5] << 8U) |
            ((uint32_t)f->data[6] << 16U) | ((uint32_t)f->data[7] << 24U);
    FDCAN_TXBAR(FDCAN1_BASE_ADDR) = (1UL << put_idx);
    return true;
}

#define USART1_ISR_REG_ERR_MASK 0x0FUL
#define USART1_ICR_REG          NS_REG32(USART1_BASE_ADDR + 0x20UL)

static void ns_fdcan1_recover_if_busoff(void) {
    uint32_t cccr = FDCAN_CCCR(FDCAN1_BASE_ADDR);
    uint32_t psr  = FDCAN_PSR(FDCAN1_BASE_ADDR);
    if (((psr & (1UL << 7U)) != 0UL) || ((cccr & FDCAN_CCCR_INIT) != 0UL)) {
        canEvents |= 4U;
        /* STM32H7 FDCAN hardware Bus-Off auto-recovery (129x11 recessive bits ~= 1.4 ms):
         * Prevents impact CAN glitches from permanently locking out 0xFD disable commands! */
        FDCAN_TXBCR(FDCAN1_BASE_ADDR) = 0xFFFFFFFFUL;
        FDCAN_IR(FDCAN1_BASE_ADDR)    = 0x3FC20008UL;
        FDCAN_CCCR(FDCAN1_BASE_ADDR)  = 0UL;
    }
}

static void ns_fdcan1_drain_rx(uint64_t now_us) {
    volatile const uint32_t *fifo = (volatile const uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    uint32_t guard = NS_RXF0_ELEMENTS;
    while (guard-- > 0UL) {
        uint32_t rxf0s = FDCAN_RXF0S(FDCAN1_BASE_ADDR);
        if ((rxf0s & 0x7FUL) == 0UL) break;
        uint32_t get_idx = (rxf0s >> 8U) & 0x3FUL;
        volatile const uint32_t *el = fifo + (get_idx * NS_RXF0_WORDS_PER_EL);
        uint32_t r0 = el[0], r1 = el[1], w2 = el[2], w3 = el[3];
        FDCAN_RXF0A(FDCAN1_BASE_ADDR) = get_idx;

        ns_can_frame_t f;
        memset(&f, 0, sizeof(f));
        f.timestamp_us = now_us;
        f.is_extended = ((r0 & (1UL << 30U)) != 0UL);
        f.is_rtr = ((r0 & (1UL << 29U)) != 0UL);
        f.can_id = f.is_extended ? (r0 & 0x1FFFFFFFUL) : ((r0 >> 18U) & 0x7FFUL);
        f.is_fd = ((r1 & (1UL << 21U)) != 0UL);
        f.dlc = (uint8_t)((r1 >> 16U) & 0x0FUL);
        f.data[0] = (uint8_t)(w2 & 0xFFUL); f.data[1] = (uint8_t)((w2 >> 8U) & 0xFFUL);
        f.data[2] = (uint8_t)((w2 >> 16U) & 0xFFUL); f.data[3] = (uint8_t)((w2 >> 24U) & 0xFFUL);
        f.data[4] = (uint8_t)(w3 & 0xFFUL); f.data[5] = (uint8_t)((w3 >> 8U) & 0xFFUL);
        f.data[6] = (uint8_t)((w3 >> 16U) & 0xFFUL); f.data[7] = (uint8_t)((w3 >> 24U) & 0xFFUL);
        if (!f.is_extended && !f.is_rtr && !f.is_fd && f.dlc == 8U) {
            if (f.can_id == NS_YAW_MST_ID) {
                (void)ns_gimbal_yaw_on_can_rx(&g_gimbal_yaw, f.data, (uint32_t)(now_us / 1000ULL));
                continue;
            }
            if (f.can_id == NS_FEEDER_CAN_RX_ID) {
                (void)ns_feeder_on_can_rx(&g_feeder, f.data, (uint32_t)(now_us / 1000ULL));
                continue;
            }
        }
        if (ns_diag_ingest_frame(&g_diag, &g_cfg, &f, NULL) == NS_PARSE_OK &&
            (f.can_id == 0x201U || f.can_id == 0x202U)) {
            unsigned side = f.can_id - 0x201U;
            TfWheelSample(&g_wheels[side], g_diag.channels[side].last_c620.raw_current);
        }
    }
}

static void ns_usart1_init(void) {
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~(7UL << 3U)) | (3UL << 3U);
    RCC_APB2ENR_REG |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR_REG;
    GPIOA_REGS->AFRH  = (GPIOA_REGS->AFRH  & ~((0xFUL << 4U) | (0xFUL << 8U))) | ((7UL << 4U) | (7UL << 8U));
    GPIOA_REGS->PUPDR = (GPIOA_REGS->PUPDR & ~((3UL << 18U) | (3UL << 20U))) | ((1UL << 18U) | (1UL << 20U));
    GPIOA_REGS->MODER = (GPIOA_REGS->MODER & ~((3UL << 18U) | (3UL << 20U))) | ((2UL << 18U) | (2UL << 20U));
    USART1_CR1_REG = 0UL;
    USART1_BRR_REG = 556UL;
    USART1_CR1_REG = (USART_CR1_FIFOEN | USART_CR1_UE | USART_CR1_TE | USART_CR1_RE);
}

static void ns_uart7_init(void) {
    RCC_AHB4ENR_REG |= RCC_AHB4ENR_GPIOEEN;
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~7UL) | 3UL;
    RCC_APB1LENR_REG |= RCC_APB1LENR_UART7EN;
    (void)RCC_APB1LENR_REG;
    GPIOE_REGS->AFRL  = (GPIOE_REGS->AFRL  & ~(0xFUL << 28U)) | (7UL << 28U);
    GPIOE_REGS->PUPDR = (GPIOE_REGS->PUPDR & ~(3UL << 14U))   | (1UL << 14U);
    GPIOE_REGS->MODER = (GPIOE_REGS->MODER & ~(3UL << 14U))   | (2UL << 14U);
    UART7_CR1_REG = 0UL;
    UART7_BRR_REG = 152UL;
    UART7_ICR_REG = 0xFFFFFFFFUL;
    UART7_CR1_REG = (USART_CR1_FIFOEN | USART_CR1_RXNEIE | USART_CR1_RE | USART_CR1_UE);
    (*(volatile uint8_t *)(uintptr_t)(0xE000E400UL + 82UL)) = 0x40U;
    NVIC_ISER2_REG = (1UL << 18U); /* Enable UART7_IRQn (82) */
}

static uint32_t ns_irq_save(void) {
    uint32_t primask;
    __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
    return primask;
}

static void ns_irq_restore(uint32_t primask) {
    __asm volatile("msr primask, %0" :: "r"(primask) : "memory");
}

static void ns_uart_tx_pump(void) {
    uint32_t pm = ns_irq_save();
    while (g_tx_tail != g_tx_head && ((USART1_ISR_REG & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART1_TDR_REG = (uint8_t)g_tx_ring[g_tx_tail];
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & 2047U);
    }
    ns_irq_restore(pm);
}

static void ns_uart_puts(const char *s) {
    uint32_t pm = ns_irq_save();
    while (*s != '\0') {
        uint16_t next = (uint16_t)((g_tx_head + 1U) & 2047U);
        if (next == g_tx_tail) break;
        g_tx_ring[g_tx_head] = *s++;
        g_tx_head = next;
    }
    while (g_tx_tail != g_tx_head && ((USART1_ISR_REG & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART1_TDR_REG = (uint8_t)g_tx_ring[g_tx_tail];
        g_tx_tail = (uint16_t)((g_tx_tail + 1U) & 2047U);
    }
    ns_irq_restore(pm);
}

static void ns_uart_put_i32(int32_t v) {
    char buf[16];
    int i = 0;
    uint32_t u;
    if (v < 0) {
        ns_uart_puts("-");
        u = (uint32_t)(-(v + 1)) + 1UL;
    } else {
        u = (uint32_t)v;
    }
    if (u == 0UL) { ns_uart_puts("0"); return; }
    while (u > 0UL && i < 15) { buf[i++] = (char)('0' + (u % 10UL)); u /= 10UL; }
    while (i > 0) { char c[2] = { buf[--i], '\0' }; ns_uart_puts(c); }
}

static void ns_uart_put_tenths(double val) {
    int32_t t = (int32_t)(val >= 0.0 ? (val * 10.0 + 0.5) : (val * 10.0 - 0.5));
    if (t < 0) { ns_uart_puts("-"); t = -t; }
    ns_uart_put_i32(t / 10); ns_uart_puts("."); ns_uart_put_i32(t % 10);
}

static uint8_t ns_crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0U, i, b;
    for (i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (b = 0U; b < 8U; ++b) crc = (uint8_t)((crc << 1U) ^ ((crc & 0x80U) ? 0xD5U : 0x00U));
    }
    return crc;
}

static void ns_uart7_poll_crsf(uint32_t now_ms) {
    while (g_u7_tail != g_u7_head) {
        uint8_t byte = g_u7_ring[g_u7_tail];
        uint32_t wire_ms = g_u7_time[g_u7_tail];
        g_radio.byte_ms = wire_ms;
        g_u7_tail = (uint8_t)(g_u7_tail + 1U);
        g_rc.rx_bytes += 1UL;
        if (g_rc.idx > 0U && (now_ms - g_rc.last_byte_ms) > 3UL) g_rc.idx = 0U;
        g_rc.last_byte_ms = now_ms;
        if (g_rc.idx == 0U && byte != 0xC8U) continue;
        if (g_rc.idx < sizeof(g_rc.buf)) g_rc.buf[g_rc.idx++] = byte;
        else { g_rc.idx = 0U; continue; }
        if (g_rc.idx < 2U) continue;
        uint8_t flen = g_rc.buf[1];
        if (flen < 2U || flen > 62U) { g_rc.idx = 0U; continue; }
        if (g_rc.idx < (uint8_t)(flen + 2U)) continue;
        g_rc.idx = 0U;
        if (ns_crsf_crc8(&g_rc.buf[2], (uint8_t)(flen - 1U)) != g_rc.buf[flen + 1U]) {
            ++g_radio.crc_err;
            continue;
        }
        if (g_rc.buf[2] == 0x14U && flen == 12U) {
            memcpy(g_radio.link, &g_rc.buf[3], sizeof(g_radio.link));
            ++g_radio.link_frames;
            g_rc.lq = g_rc.buf[5];
            g_rc.last_link_ms = now_ms;
            g_rc.link_seen = true;
        } else if (g_rc.buf[2] == 0x16U && flen == 24U) {
            uint8_t i;
            for (i = 0U; i < 16U; ++i) {
                uint32_t bitpos = (uint32_t)i * 11UL;
                uint32_t bytepos = 3UL + (bitpos >> 3U);
                uint32_t shift = bitpos & 7UL;
                uint32_t bits = (uint32_t)g_rc.buf[bytepos] |
                                ((uint32_t)g_rc.buf[bytepos + 1U] << 8U);
                if (shift > 5UL) bits |= ((uint32_t)g_rc.buf[bytepos + 2U] << 16U);
                g_rc.ch[i] = (uint16_t)((bits >> shift) & 0x7FFUL);
            }
            g_rc.last_ch_ms = now_ms;
            g_radio.wire_ms = wire_ms;
            g_rc.ch_frames += 1UL;
            g_rc.valid = true;
        }
    }
}

static int32_t ns_round_to_i32(double x) {
    return (int32_t)(x >= 0.0 ? (x + 0.5) : (x - 0.5));
}

static int16_t ns_clamp_i16(int32_t v) {
    if (v > 32767L) return 32767;
    if (v < -32768L) return -32768;
    return (int16_t)v;
}

static int16_t tfMilli(double v)
{
    return ns_clamp_i16(ns_round_to_i32(v * 1000.0));
}

static void tfFillInputs(ns_tf_sample_t *s, const ns_vmc_request_t *req,
                         const ns_vmc_output_t *out)
{
    s->rtc = Mc02ClockGet(s->t_ms);
    s->rtcStatus = Mc02ClockStatus(s->t_ms);
    s->rtcBoot = Mc02ClockBoot();
    s->reset_flags = Mc02ResetFlags();
    s->dropped = g_tf_ring.dropped;
    s->lock = (uint16_t)out->lock_mask;
    s->stop_event = g_stop_pending;
    s->stop = g_stop;
    s->rc = g_radio;
    memcpy(s->rc.ch, g_rc.ch, sizeof(s->rc.ch));
    s->rc.frames = g_rc.ch_frames;
    s->rc.bytes = g_rc.rx_bytes;
    s->rc.uart_err = g_u7_ore_cnt;
    s->rc.overflow = g_u7_drops;
    s->rc.fresh = req->rc_fresh;
    s->rc.spin = req->spin_top_enable;
    s->rc.boost = req->boost_enable;
    s->rc.aux = req->combat_aux_enable;
    s->rc.low_seen = g_ch11_low_seen;
    s->rc.ch5_ready = g_state.ch5_low_seen;
    s->rc.spin_ready = g_spin_low_seen;
    s->rc.s2_ready = g_s2_center_seen;
    s->cmd_v = tfMilli(req->cmd_vel_mps);
    s->cmd_strafe = tfMilli(req->cmd_strafe_mps);
    s->cmd_yaw = tfMilli(req->cmd_yaw_rads);
    s->cmd_roll = tfMilli(req->cmd_roll_ref_rad);
    s->cmd_leg_l = tfMilli(req->cmd_leg_l_m);
    s->cmd_leg_r = tfMilli(req->cmd_leg_r_m);
    s->v_ref = tfMilli(g_state.vel_ref_mps);
    s->pos_mm = tfMilli(g_state.pos_m);
    s->posFeedbackMm = tfMilli(out->posFeedbackM);
    s->holdDvMms = tfMilli(out->holdSpeedMps);
    s->pitchFb = tfMilli(out->pitchFb);
    s->legRelative = tfMilli(0.5 * (out->leg_l.theta0_dot_rads + out->leg_r.theta0_dot_rads));
    s->legRate = tfMilli(g_state.dtheta_filt);
    s->legGyro = tfMilli(out->legGyro);
    s->tpCmd = tfMilli(0.5 * (out->tp_nm[0] + out->tp_nm[1]));
    s->tpFeedback = tfMilli(out->tpFeedback);
    s->hipAgeMs = 0U;
    for (unsigned i = 0; i < 4U; ++i) {
        const ns_channel_diag_t *hip = &g_diag.channels[NS_CH_J3 + i];
        uint32_t age = s->t_ms - (uint32_t)(hip->last_rx_ts_us / 1000ULL);
        if (!hip->seen_valid_state || age > UINT16_MAX) age = UINT16_MAX;
        if (age > s->hipAgeMs) s->hipAgeMs = (uint16_t)age;
    }
    s->theta_cd = ns_clamp_i16(ns_round_to_i32(out->theta_world_deg * 100.0));
    s->com_um = ns_clamp_i16(ns_round_to_i32(g_state.com_offset_trim_m * 1000000.0));
    s->brake = out->mode == NS_VMC_MODE_BALANCE && g_state.braking;
    s->hold = out->mode == NS_VMC_MODE_BALANCE && !out->spin_active && g_state.hold_active;
    s->hold_permille = s->hold ? tfMilli(g_state.hold_blend) : 0;
    s->spin = out->spin_active;
    s->spin_exit = g_state.spin_exiting;
    s->power = g_supply;
    g_last_mv = g_supply.mv;
    g_last_adc_n = g_supply.count;
    g_supply = (ns_tf_power_t){0};
    for (unsigned i = 0; i < 2U; ++i) {
        const ns_channel_diag_t *ch = &g_diag.channels[i];
        ns_tf_wheel_t *w = &s->wheel[i];
        *w = g_wheels[i];
        g_wheels[i] = (ns_tf_wheel_t){0};
        w->age_ms = UINT16_MAX;
        w->cmd = out->wheel_c620_raw[i];
        if (ch->seen_valid_state) {
            uint32_t age = s->t_ms - (uint32_t)(ch->last_rx_ts_us / 1000ULL);
            w->age_ms = age < UINT16_MAX ? (uint16_t)age : UINT16_MAX;
            w->fresh = age <= g_params.wheel_timeout_ms;
            w->raw = ch->last_c620.raw_current;
            w->rpm = ch->last_c620.rotor_rpm;
            s->rotor[i] = ch->last_c620.rotor_raw;
            w->temp_c = ch->last_c620.temperature_c;
        }
    }
}

static void tfPrintInputs(uint32_t now)
{
    ns_tf_time_t t = Mc02ClockGet(now);
    ns_uart_puts("[TF2] ms="); ns_uart_put_i32((int32_t)now);
    ns_uart_puts(" rtc="); ns_uart_put_i32(Mc02ClockStatus(now));
    ns_uart_puts(" boot="); ns_uart_put_i32(Mc02ClockBoot());
    ns_uart_puts(" date="); ns_uart_put_i32(t.valid ? (2000 + t.year) * 10000 + t.month * 100 + t.day : 0);
    ns_uart_puts(" time="); ns_uart_put_i32(t.hour * 10000 + t.minute * 100 + t.second);
    ns_uart_puts(" mv="); ns_uart_put_i32(g_last_mv);
    ns_uart_puts(" n="); ns_uart_put_i32(g_last_adc_n);
    ns_uart_puts(" age="); ns_uart_put_i32(g_rc.valid ? (int32_t)(now - g_rc.last_ch_ms) : -1);
    ns_uart_puts(" err="); ns_uart_put_i32((int32_t)g_radio.crc_err);
    ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_u7_ore_cnt);
    ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_u7_drops);
    ns_uart_puts(" ma=");
    for (unsigned i = 0; i < 2U; ++i) {
        const ns_channel_diag_t *ch = &g_diag.channels[i];
        if (i) ns_uart_puts("/");
        if (ch->seen_valid_state && now - (uint32_t)(ch->last_rx_ts_us / 1000ULL) <= g_params.wheel_timeout_ms) {
            ns_uart_put_i32(TfCurrentMa(ch->last_c620.raw_current));
        } else {
            ns_uart_puts("-");
        }
    }
    ns_uart_puts(" stop="); ns_uart_put_i32(g_stop.reason);
    ns_uart_puts(" drop="); ns_uart_put_i32((int32_t)g_tf_ring.dropped);
    ns_uart_puts("\r\n");
}

void PendSV_Handler(void) {
    static uint32_t lastCtrlMs;
    static uint8_t maxGapMs;
    uint32_t now_ms = g_ns_systick_ms;
    uint64_t now_us = (uint64_t)now_ms * 1000ULL;
    ns_vmc_request_t req;
    ns_vmc_output_t  out;
    ns_can_frame_t   tx;
    bool rc_ok;
    uint8_t prev_mode = g_ctrl_mode_latest;
    bool prev_ok = g_radio.ok != 0U;
    uint32_t i;

    ns_iwdg_feed();
    Mc02PowerStart();

    if ((GPIOA_REGS->IDR & (1UL << 15U)) == 0UL) {
        g_user_force_stop = true;
        g_radio.estop |= 1U;
    }
    if ((USART1_ISR_REG & USART1_ISR_REG_ERR_MASK) != 0UL) {
        USART1_ICR_REG = USART1_ISR_REG_ERR_MASK;
    }
    while ((USART1_ISR_REG & USART_ISR_RXNE) != 0UL) {
        uint8_t ch = (uint8_t)(USART1_RDR_REG & 0xFFUL);
        if (ch == 'x' || ch == 'X' || ch == ' ') {
            g_user_force_stop = true;
            g_radio.estop |= 2U;
        }
        else if (ch == 'c' || ch == 'C') g_cal_req = true;
        else if (ch == 's' || ch == 'S' || ch == 'l' || ch == 'L' ||
                 ch == 'r' || ch == 'R' || ch == 'w' || ch == 'W') {
            g_tf_cmd = ch;
        } else if (ch == 'd' || ch == 'D') {
            if (g_log_count > 0U && g_dump_rem == 0U) {
                g_dump_rem = g_log_count;
                g_dump_idx = (g_log_count < NS_VMC_LOG_CAP) ? 0U : g_log_head;
                ns_uart_puts("#VMC_LOG_START t_ms,mode,phi,th,L_mm,v_mms,twA,tpNm,f0N\r\n");
            } else if (g_log_count == 0U) {
                ns_uart_puts("#VMC_LOG_EMPTY\r\n");
            }
        }
    }

    ns_uart_tx_pump();
    ns_uart7_poll_crsf(now_ms);
    mc02_hi91_poll(now_ms);
    mc02_rs485_rt_poll(now_ms);
    ns_fdcan1_recover_if_busoff();
    ns_fdcan1_drain_rx(now_us);
    (void)ns_mc02_bmi088_poll_vmc(now_us, &g_bmi_imu, prev_mode == NS_VMC_MODE_BALANCE);
    (void)ns_hi91_to_vmc_imu(&g_hi_imu_st, mc02_hi91_latest(), now_ms, now_us, &g_hi_imu);
    (void)ns_dual_imu_fuse(&g_dual_imu_st, &g_bmi_imu, &g_hi_imu, now_us, 0.002, &g_imu);

    rc_ok = g_rc.valid && ((now_ms - g_rc.last_ch_ms) <= 150UL) &&
            (!g_rc.link_seen || (g_rc.lq > 0U && (now_ms - g_rc.last_link_ms) <= 1200UL));
    if (rc_ok && g_rc.ch[10] >= 172U && g_rc.ch[10] <= 430U) {
        g_ch11_low_seen = true;
        g_user_force_stop = false; /* CH11 low clears software emergency stop */
        g_radio.estop = 0U;
    }
    if (!rc_ok) {
        g_ch11_low_seen = false;
        g_spin_low_seen = false;
    }
    if (rc_ok && g_rc.ch[7] >= 760U && g_rc.ch[7] <= 1220U) {
        g_s2_center_seen = true;
    }
    if (rc_ok && g_rc.ch[11] <= 600U) {
        g_spin_low_seen = true;
    }

    memset(&req, 0, sizeof(req));
    req.rc_fresh          = rc_ok && !g_user_force_stop;
    req.arm_ch11_high     = rc_ok && g_ch11_low_seen && (g_rc.ch[10] >= 1500U && g_rc.ch[10] <= 1811U);
    req.engage_ch5_high   = rc_ok && (g_rc.ch[4] >= 1550U && g_rc.ch[4] <= 1811U);
    req.spin_top_enable   = rc_ok && g_spin_low_seen && (g_rc.ch[11] >= 1500U && g_rc.ch[11] <= 1811U);
    req.boost_enable      = false; /* CH6 disabled per user request */
    req.combat_aux_enable = false; /* CH10 disabled per user request */
    req.cmd_leg_l_m       = g_params.leg_len_min_m;
    req.cmd_leg_r_m       = g_params.leg_len_min_m;
    req.power_limit_scale = 1.0;

    if (rc_ok) {
        double drive = ((double)((int32_t)g_rc.ch[1] - 992)) / 820.0;
        double turn  = ((double)((int32_t)g_rc.ch[0] - 992)) / 820.0;
        double leg_u = ((double)(1811 - (int32_t)g_rc.ch[6])) / (1811.0 - 172.0);
        double s2_u  = ((double)((int32_t)g_rc.ch[7] - 992)) / 820.0;
        bool   sd_mid = (g_rc.ch[8] >= 700U && g_rc.ch[8] <= 1300U); /* SD (CH9) middle = force level! */
        if (drive > -0.06 && drive < 0.06) drive = 0.0;
        if (turn  > -0.06 && turn  < 0.06) turn  = 0.0;
        if (s2_u  > -0.10 && s2_u  < 0.10) s2_u  = 0.0;
        if (drive >  1.0) drive =  1.0; else if (drive < -1.0) drive = -1.0;
        if (turn  >  1.0) turn  =  1.0; else if (turn  < -1.0) turn  = -1.0;
        if (s2_u  >  1.0) s2_u  =  1.0; else if (s2_u  < -1.0) s2_u  = -1.0;
        if (leg_u <  0.0) leg_u =  0.0; else if (leg_u >  1.0) leg_u =  1.0;
        double l_cmd = g_params.leg_len_min_m +
                       leg_u * (g_params.leg_len_max_m - g_params.leg_len_min_m);
        if (req.spin_top_enable) {
            /* During Spin-Top: CH2 = operator forward/back, CH1 = operator left/right strafe! */
            req.cmd_vel_mps    =  drive * g_params.spin_max_vel_mps;
            req.cmd_strafe_mps = -turn  * g_params.spin_max_vel_mps;
            req.cmd_yaw_rads   =  0.0;
        } else {
            req.cmd_vel_mps    =  drive * (req.boost_enable ? 2.00 : 1.50);
            req.cmd_strafe_mps =  0.0;
            req.cmd_yaw_rads   = -turn  * 2.40;
        }
        req.cmd_leg_l_m      =  l_cmd;
        req.cmd_leg_r_m      =  l_cmd;
        /* SD (CH9) middle ALWAYS forces legs symmetrically level (overrides S2)! */
        req.cmd_roll_ref_rad =  (!sd_mid && g_s2_center_seen)
                                    ? (s2_u * g_params.roll_ref_max_rad)
                                    : 0.0;
    }

    ns_vmc_lqr_step(&g_state, &g_params, &g_diag, &g_imu, &req, now_us, &out);
    g_ctrl_mode_latest = (uint8_t)out.mode;

    for (i = 0UL; i < 4UL; ++i) {
        uint16_t esc_id = (uint16_t)(3U + i);
        if (!out.hip_enable[i]) {
            g_hip_enabled_sent[i] = false;
            ns_can_encode_dm_disable(esc_id, &tx);
            (void)ns_fdcan1_tx_frame(&tx);
        } else if (!g_hip_enabled_sent[i]) {
            g_hip_enabled_sent[i] = true;
            ns_can_encode_dm_enable(esc_id, &tx);
            (void)ns_fdcan1_tx_frame(&tx);
        } else {
            ns_can_encode_dm_mit(esc_id, out.hip_p_des_raw[i], 0.0,
                                 out.hip_kp[i], out.hip_kd[i], out.hip_tff_nm[i],
                                 12.5, 45.0, 54.0, &tx);
            (void)ns_fdcan1_tx_frame(&tx);
        }
    }

    ns_can_encode_c620_0x200(out.wheel_c620_raw[0], out.wheel_c620_raw[1], 0, 0, &tx);
    (void)ns_fdcan1_tx_frame(&tx);

    /* Dual-MC02 Gimbal (Yaw 0x008/0x018 + Feeder 0x207 + USART2-485 500 Hz Master) */
    {
        bool can1_busoff = ((FDCAN_PSR(FDCAN1_BASE_ADDR) & (1UL << 7U)) != 0UL) ||
                           ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL);
        bool hard_estop  = g_user_force_stop || (out.mode == NS_VMC_MODE_FAULT_LATCHED);
        bool upper_on    = mc02_rs485_rt_is_online(now_ms);
        const ns_rs485_slave_msg_t *up = mc02_rs485_rt_latest_slave();
        bool ch_still    = (fabs(out.vel_est_mps) < 0.08) && (fabs(g_imu.yaw_rate_rad_s) < 0.12);
        ns_gimbal_yaw_in_t yin;
        ns_feeder_in_t     fin;
        ns_rs485_master_msg_t mmsg;

        ns_crsf_decode_gimbal(g_rc.ch, rc_ok, req.arm_ch11_high, hard_estop,
                              req.spin_top_enable, &g_fire_low_seen, &g_gimbal_cmd);

        memset(&yin, 0, sizeof(yin));
        yin.now_ms             = now_ms;
        yin.bus_off            = can1_busoff;
        yin.allow_enable       = g_gimbal_cmd.gimbal_allow;
        yin.upper_online       = upper_on;
        yin.robot_mode         = g_gimbal_cmd.mode;
        yin.rc_yaw_stick       = g_gimbal_cmd.yaw_stick;
        yin.chassis_omega_rads = g_imu.valid ? (float)g_imu.yaw_rate_rad_s : 0.0f;
        yin.chassis_stationary = ch_still;
        if (upper_on && up != NULL) {
            yin.upper = *up;
        }
        if (ns_gimbal_yaw_step(&g_gimbal_yaw, &yin, &tx)) {
            (void)ns_fdcan1_tx_frame(&tx);
        }

        memset(&fin, 0, sizeof(fin));
        fin.now_ms             = now_ms;
        fin.bus_off            = can1_busoff;
        fin.allow_enable       = g_gimbal_cmd.gimbal_allow;
        fin.upper_online       = upper_on;
        fin.yaw_running        = (g_gimbal_yaw.phase == NS_YAW_PHASE_RUNNING);
        fin.pitch_running      = upper_on && ((up->upper_flags & NS_UFLAG_PITCH_RUNNING) != 0U);
        fin.fric_ready_to_fire = upper_on && ((up->upper_flags & NS_UFLAG_FRIC_READY) != 0U);
        fin.vision_tracking    = upper_on && ((up->upper_flags & NS_UFLAG_VIS_TRACKING) != 0U);
        fin.robot_mode         = g_gimbal_cmd.mode;
        if (ns_feeder_step(&g_feeder, &fin, &tx)) {
            (void)ns_fdcan1_tx_frame(&tx);
        }

        memset(&mmsg, 0, sizeof(mmsg));
        mmsg.seq                = g_rs485_seq++;
        mmsg.robot_mode         = (uint8_t)g_gimbal_cmd.mode;
        mmsg.flags              = (g_gimbal_cmd.gimbal_allow ? NS_MFLAG_GIMBAL_ALLOW : 0U) |
                                  (hard_estop ? NS_MFLAG_HARD_ESTOP : 0U) |
                                  ((out.mode == NS_VMC_MODE_BALANCE) ? NS_MFLAG_CHASSIS_BALANCE : 0U) |
                                  ((g_gimbal_yaw.phase == NS_YAW_PHASE_RUNNING) ? NS_MFLAG_YAW_RUNNING : 0U) |
                                  (g_gimbal_yaw.online ? NS_MFLAG_YAW_ONLINE : 0U) |
                                  (rc_ok ? NS_MFLAG_RC_FRESH : 0U) |
                                  (ch_still ? NS_MFLAG_CHASSIS_STILL : 0U);
        mmsg.rc_pitch_stick     = g_gimbal_cmd.pitch_stick;
        mmsg.rc_yaw_stick       = g_gimbal_cmd.yaw_stick;
        mmsg.yaw_rel_rad        = g_gimbal_yaw.yaw_rel_rad;
        mmsg.yaw_motor_vel_rads = g_gimbal_yaw.speed_rads;
        mmsg.chassis_omega_rads = g_imu.valid ? (float)g_imu.yaw_rate_rad_s : 0.0f;
        mmsg.lower_time_ms      = now_ms;
        mmsg.feeder_rpm         = g_feeder.rpm;
        mmsg.feeder_flags       = (g_feeder.online ? NS_FFLAG_ONLINE : 0U) |
                                  (g_feeder.feeding ? NS_FFLAG_FEEDING : 0U) |
                                  (g_feeder.stall_flag ? NS_FFLAG_STALL : 0U);
        mmsg.yaw_state          = (uint8_t)(((g_gimbal_yaw.phase & 0x0FU) << 4U) |
                                            (g_gimbal_yaw.motor_state & 0x0FU));
        (void)mc02_rs485_rt_send_master(&mmsg);
    }

    /* 电机指令已经发出。此处只采样，不等转换、不读时钟总线、不写卡。 */
    uint32_t gap = now_ms - lastCtrlMs;
    if (lastCtrlMs != 0U && gap > maxGapMs) maxGapMs = gap > 255U ? 255U : (uint8_t)gap;
    lastCtrlMs = now_ms;
    Mc02PowerCollect(&g_supply);
    g_radio.ok = rc_ok;
    g_radio.seen = g_rc.valid;
    g_radio.link_seen = g_rc.link_seen;
    g_radio.ch_ms = g_rc.last_ch_ms;
    g_radio.link_ms = g_rc.last_link_ms;
    g_radio.arm = req.arm_ch11_high;
    g_radio.engage = req.engage_ch5_high;
    bool stopped = TfUpdateStop(&g_stop, prev_mode, (uint8_t)out.mode,
                                (uint16_t)out.lock_mask, &g_radio, now_ms);
    if (stopped) g_stop_pending = true;
    bool periodic = ++g_tf_div >= 5U;
    if (periodic) g_tf_div = 0U;
    /* 停机或接收状态变化时额外记一行，不打乱原有的 100 Hz 采样。 */
    if (periodic || stopped || rc_ok != prev_ok) {
        ns_tf_sample_t s;
        double bmi_gyro_dps[3] = {0.0, 0.0, 0.0};
        double bmi_acc_g[3]    = {0.0, 0.0, 0.0};
        const ns_hi91_t *h = mc02_hi91_latest();
        ns_mc02_bmi088_get_body_raw(bmi_gyro_dps, bmi_acc_g);
        memset(&s, 0, sizeof(s));
        s.t_ms = now_ms;
        s.mode = (uint8_t)out.mode;
        s.bmi_valid = g_bmi_imu.valid ? 1U : 0U;
        s.pitchCorrUrad = ns_clamp_i16(ns_round_to_i32(Mc02TakePitchCorrection() * 1.0e6));
        s.bmi_rpy_mdeg[0]  = ns_round_to_i32(g_bmi_imu.roll_rad  * NS_RAD_TO_DEG * 1000.0);
        s.bmi_rpy_mdeg[1]  = ns_round_to_i32(g_bmi_imu.pitch_rad * NS_RAD_TO_DEG * 1000.0);
        s.bmi_rpy_mdeg[2]  = ns_round_to_i32(g_bmi_imu.yaw_rad   * NS_RAD_TO_DEG * 1000.0);
        s.bmi_gyro_mdps[0] = ns_round_to_i32(bmi_gyro_dps[0] * 1000.0);
        s.bmi_gyro_mdps[1] = ns_round_to_i32(bmi_gyro_dps[1] * 1000.0);
        s.bmi_gyro_mdps[2] = ns_round_to_i32(bmi_gyro_dps[2] * 1000.0);
        s.bmi_acc_mg[0]    = ns_clamp_i16(ns_round_to_i32(bmi_acc_g[0] * 1000.0));
        s.bmi_acc_mg[1]    = ns_clamp_i16(ns_round_to_i32(bmi_acc_g[1] * 1000.0));
        s.bmi_acc_mg[2]    = ns_clamp_i16(ns_round_to_i32(bmi_acc_g[2] * 1000.0));

        s.hi_fresh   = ns_hi91_fresh_hi14r(h, now_ms) ? 1U : 0U;
        s.hi_frames  = h->frames;
        s.hi_sms     = h->sensor_ms;
        s.hi_rxms    = h->rx_ms;
        s.hi_status  = h->status;
        s.hi_crc_err = (uint16_t)((h->crc_errors > 65535UL) ? 65535UL : h->crc_errors);
        s.hi_rpy_mdeg[0]  = ns_round_to_i32((double)h->rpy_deg[0]  * 1000.0);
        s.hi_rpy_mdeg[1]  = ns_round_to_i32((double)h->rpy_deg[1]  * 1000.0);
        s.hi_rpy_mdeg[2]  = ns_round_to_i32((double)h->rpy_deg[2]  * 1000.0);
        s.hi_gyro_mdps[0] = ns_round_to_i32((double)h->gyro_dps[0] * 1000.0);
        s.hi_gyro_mdps[1] = ns_round_to_i32((double)h->gyro_dps[1] * 1000.0);
        s.hi_gyro_mdps[2] = ns_round_to_i32((double)h->gyro_dps[2] * 1000.0);
        s.hi_acc_mg[0]    = ns_clamp_i16(ns_round_to_i32((double)h->accel_g[0] * 1000.0));
        s.hi_acc_mg[1]    = ns_clamp_i16(ns_round_to_i32((double)h->accel_g[1] * 1000.0));
        s.hi_acc_mg[2]    = ns_clamp_i16(ns_round_to_i32((double)h->accel_g[2] * 1000.0));

        s.phi_err_d10 = ns_clamp_i16(ns_round_to_i32(out.pitch_err_deg * 10.0));
        s.l_l_mm      = ns_clamp_i16(ns_round_to_i32(out.leg_l.L0_m * 1000.0));
        s.l_r_mm      = ns_clamp_i16(ns_round_to_i32(out.leg_r.L0_m * 1000.0));
        s.v_mms       = ns_clamp_i16(ns_round_to_i32(out.vel_est_mps * 1000.0));
        tfFillInputs(&s, &req, &out);
        s.ctrlGapMs = maxGapMs;
        s.canEvents = canEvents;
        if (ns_tf_ring_push(&g_tf_ring, &s)) {
            g_stop_pending = false;
            maxGapMs = 0U;
            canEvents = 0U;
        }
    }

    if (out.mode == NS_VMC_MODE_STAND_UP || out.mode == NS_VMC_MODE_BALANCE) {
        if (!g_log_active) {
            g_log_count = 0U; g_log_head = 0U; g_ctrl_next_bb_ms = now_ms; g_log_active = true;
        }
        if ((int32_t)(now_ms - g_ctrl_next_bb_ms) >= 0) { /* Exact 100.0 Hz deadline scheduling */
            ns_vmc_log_t *e = &g_log[g_log_head];
            do { g_ctrl_next_bb_ms += 10UL; } while ((int32_t)(now_ms - g_ctrl_next_bb_ms) >= 0);
            e->t_ms     = out.mode_elapsed_ms;
            e->mode     = (uint8_t)out.mode;
            e->phi_d10  = (int16_t)(out.pitch_err_deg * 10.0);
            e->th_d10   = (int16_t)(out.theta_world_deg * 10.0);
            e->l_mm     = (int16_t)(out.leg_l.L0_m * 1000.0);
            e->v_mms    = (int16_t)(out.vel_est_mps * 1000.0);
            e->tw_l_d10 = (int16_t)(out.wheel_out_amps[0] * 10.0);
            e->tp_l_d10 = (int16_t)(out.tp_nm[0] * 10.0);
            e->f0_l_d10 = (int16_t)(out.f0_n[0] * 10.0);
            g_log_head = (uint16_t)((g_log_head + 1U) % NS_VMC_LOG_CAP);
            if (g_log_count < NS_VMC_LOG_CAP) ++g_log_count;
        }
    } else {
        g_log_active = false;
    }

    if (mc02_tf_is_busy_uart()) {
        return;
    }

    if (g_cal_req) {
        uint32_t ci;
        g_cal_req = false;
        ns_uart_puts("#CAL_IMU p_raw="); ns_uart_put_tenths(g_imu.pitch_rad * NS_RAD_TO_DEG);
        ns_uart_puts(" r_raw="); ns_uart_put_tenths(g_imu.roll_rad * NS_RAD_TO_DEG);
        ns_uart_puts(" dp="); ns_uart_put_tenths(g_imu.pitch_rate_rad_s * NS_RAD_TO_DEG);
        ns_uart_puts(" dr="); ns_uart_put_tenths(g_imu.roll_rate_rad_s * NS_RAD_TO_DEG);
        ns_uart_puts(" phi_e="); ns_uart_put_tenths(out.pitch_err_deg);
        ns_uart_puts(" cx_tr="); ns_uart_put_tenths(g_state.com_offset_trim_m * 1000.0);
        ns_uart_puts(" pos="); ns_uart_put_i32((int32_t)(out.pos_m * 1000.0));
        ns_uart_puts("\r\n#CAL_LEG L="); ns_uart_put_i32((int32_t)(out.leg_l.L0_m * 1000.0));
        ns_uart_puts("/"); ns_uart_put_i32((int32_t)(out.leg_r.L0_m * 1000.0));
        ns_uart_puts(" th0="); ns_uart_put_tenths(out.leg_l.theta0_rad * NS_RAD_TO_DEG);
        ns_uart_puts("/"); ns_uart_put_tenths(out.leg_r.theta0_rad * NS_RAD_TO_DEG);
        ns_uart_puts(" th="); ns_uart_put_tenths(out.theta_world_deg);
        ns_uart_puts(" FN="); ns_uart_put_tenths(out.fn_left_n);
        ns_uart_puts("/"); ns_uart_put_tenths(out.fn_right_n);
        ns_uart_puts(" F0="); ns_uart_put_tenths(out.f0_n[0]);
        ns_uart_puts("/"); ns_uart_put_tenths(out.f0_n[1]);
        ns_uart_puts("\r\n#CAL_RC");
        for (ci = 0UL; ci < 12UL; ++ci) {
            ns_uart_puts(" "); ns_uart_put_i32((int32_t)(ci + 1UL));
            ns_uart_puts(":"); ns_uart_put_i32((int32_t)g_rc.ch[ci]);
        }
        ns_uart_puts("\r\n");
    } else if (g_dump_rem > 0U && ((now_ms - g_ctrl_last_log_ms) >= 24UL)) {
        const ns_vmc_log_t *e = &g_log[g_dump_idx];
        g_ctrl_last_log_ms = now_ms;
        ns_uart_puts("@VL,");
        ns_uart_put_i32((int32_t)e->t_ms); ns_uart_puts(",");
        ns_uart_put_i32((int32_t)e->mode); ns_uart_puts(",");
        ns_uart_put_tenths((double)e->phi_d10 * 0.1); ns_uart_puts(",");
        ns_uart_put_tenths((double)e->th_d10 * 0.1); ns_uart_puts(",");
        ns_uart_put_i32((int32_t)e->l_mm); ns_uart_puts(",");
        ns_uart_put_i32((int32_t)e->v_mms); ns_uart_puts(",");
        ns_uart_put_tenths((double)e->tw_l_d10 * 0.1); ns_uart_puts(",");
        ns_uart_put_tenths((double)e->tp_l_d10 * 0.1); ns_uart_puts(",");
        ns_uart_put_tenths((double)e->f0_l_d10 * 0.1); ns_uart_puts("\r\n");
        g_dump_idx = (uint16_t)((g_dump_idx + 1U) % NS_VMC_LOG_CAP);
        --g_dump_rem;
        if (g_dump_rem == 0U) ns_uart_puts("#VMC_LOG_END\r\n");
    } else if ((now_ms - g_ctrl_last_log_ms) >= 100UL) {
        g_ctrl_last_log_ms = now_ms;
        ns_uart_puts("["); ns_uart_puts(ns_vmc_mode_str(out.mode)); ns_uart_puts("] ");
        ns_uart_puts("phi="); ns_uart_put_tenths(out.pitch_err_deg);
        ns_uart_puts(" rol="); ns_uart_put_tenths(out.roll_deg);
        ns_uart_puts(" th="); ns_uart_put_tenths(out.theta_world_deg);
        ns_uart_puts(" L="); ns_uart_put_i32((int32_t)(out.leg_l.L0_m * 1000.0));
        ns_uart_puts("/"); ns_uart_put_i32((int32_t)(out.leg_r.L0_m * 1000.0));
        ns_uart_puts(" v="); ns_uart_put_i32((int32_t)(out.vel_est_mps * 1000.0));
        ns_uart_puts(" A="); ns_uart_put_tenths(out.wheel_out_amps[0]);
        ns_uart_puts("/"); ns_uart_put_tenths(out.wheel_out_amps[1]);
        ns_uart_puts(" Tp="); ns_uart_put_tenths(out.tp_nm[0]);
        ns_uart_puts(" F0="); ns_uart_put_i32((int32_t)out.f0_n[0]);
        ns_uart_puts("/"); ns_uart_put_i32((int32_t)out.f0_n[1]);
        ns_uart_puts(" sp="); ns_uart_put_i32(out.spin_active ? 1 : 0);
        ns_uart_puts(" lock="); ns_uart_put_i32((int32_t)out.lock_mask);
        ns_uart_puts(" rc="); ns_uart_put_i32(rc_ok ? 1 : 0);
        ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_rc.lq);
        ns_uart_puts(" c11="); ns_uart_put_i32((int32_t)g_rc.ch[10]);
        ns_uart_puts(" c5="); ns_uart_put_i32((int32_t)g_rc.ch[4]);
        ns_uart_puts(" rx="); ns_uart_put_i32((int32_t)g_rc.rx_bytes);
        ns_uart_puts(" tf="); ns_uart_put_i32(mc02_tf_is_mounted() ? 1 : 0);
        if (!mc02_tf_is_mounted()) {
            ns_uart_puts("("); ns_uart_put_i32(mc02_tf_last_err());
            ns_uart_puts("/"); ns_uart_put_i32(SdSpiLastErr());
            ns_uart_puts(")");
        }
        ns_uart_puts("\r\n");
        if (out.mode == NS_VMC_MODE_PREVIEW || out.mode == NS_VMC_MODE_FAULT_LATCHED) {
            static uint32_t last_gmb_ms;
            if ((now_ms - last_gmb_ms) >= 500U) {
                const ns_rs485_slave_msg_t *up = mc02_rs485_rt_latest_slave();
                bool uon = mc02_rs485_rt_is_online(now_ms);
                last_gmb_ms = now_ms;
                ns_uart_puts("[GMB] rs="); ns_uart_put_i32(uon ? 1 : 0);
                ns_uart_puts("("); ns_uart_put_i32((int32_t)mc02_rs485_rt_rx_ok());
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)mc02_rs485_rt_rx_err());
                ns_uart_puts(") rm="); ns_uart_put_i32((int32_t)g_gimbal_cmd.mode);
                ns_uart_puts(" yaw="); ns_uart_put_i32(g_gimbal_yaw.online ? 1 : 0);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_gimbal_yaw.pos_raw);
                ns_uart_puts("/"); ns_uart_put_tenths((double)g_gimbal_yaw.yaw_rel_rad * NS_RAD_TO_DEG);
                ns_uart_puts(" fd="); ns_uart_put_i32(g_feeder.online ? 1 : 0);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)g_feeder.rpm);
                ns_uart_puts(" up="); ns_uart_put_i32(uon ? (int32_t)up->upper_flags : 0);
                ns_uart_puts(" fr="); ns_uart_put_i32(uon ? (int32_t)up->fric_rpm_avg : 0);
                ns_uart_puts("\r\n");
            }
            static uint32_t last_tf_ms;
            if (now_ms - last_tf_ms >= 1000U) {
                last_tf_ms = now_ms;
                tfPrintInputs(now_ms);
            }
            static uint32_t last_hi_ms = 0UL;
            if ((now_ms - last_hi_ms) >= 350UL) {
                const ns_hi91_t *h = mc02_hi91_latest();
                uint8_t raw[32];
                uint32_t rn = mc02_hi91_sample_raw(raw);
                uint16_t stog = 0U, slvl = 0U;
                uint32_t ri, e_fe = 0UL, e_ore = 0UL, e_full = 0UL;
                static const char hex[] = "0123456789ABCDEF";
                mc02_hi91_get_scan(&stog, &slvl);
                mc02_hi91_error_detail(&e_fe, &e_ore, &e_full);
                last_hi_ms = now_ms;
                ns_uart_puts("[HI91] bd="); ns_uart_put_i32((int32_t)mc02_hi91_baud());
                ns_uart_puts(" sw="); ns_uart_put_i32((int32_t)mc02_hi91_swap());
                ns_uart_puts(" rx="); ns_uart_put_i32((int32_t)mc02_hi91_bytes());
                ns_uart_puts(" er="); ns_uart_put_i32((int32_t)mc02_hi91_errors());
                ns_uart_puts("("); ns_uart_put_i32((int32_t)e_fe);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)e_ore);
                ns_uart_puts("/"); ns_uart_put_i32((int32_t)e_full);
                ns_uart_puts(") frm="); ns_uart_put_i32((int32_t)h->frames);
                ns_uart_puts(" fr="); ns_uart_put_i32(ns_hi91_fresh_hi14r(h, now_ms) ? 1 : 0);
                ns_uart_puts(" st="); ns_uart_put_i32((int32_t)h->status);
                ns_uart_puts(" rej="); ns_uart_put_i32((int32_t)h->rejected);
                ns_uart_puts(" tog="); ns_uart_put_i32((int32_t)stog);
                ns_uart_puts(" lvl="); ns_uart_put_i32((int32_t)slvl);
                if (h->frames > 0UL) {
                    ns_uart_puts(" rpy="); ns_uart_put_tenths((double)h->rpy_deg[0]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->rpy_deg[1]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->rpy_deg[2]);
                    ns_uart_puts(" gyr="); ns_uart_put_tenths((double)h->gyro_dps[0]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->gyro_dps[1]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->gyro_dps[2]);
                    ns_uart_puts(" acc="); ns_uart_put_tenths((double)h->accel_g[0]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->accel_g[1]);
                    ns_uart_puts("/"); ns_uart_put_tenths((double)h->accel_g[2]);
                } else if (rn > 0UL) {
                    ns_uart_puts(" hex=");
                    for (ri = 0UL; ri < rn && ri < 12UL; ++ri) {
                        char hx[4] = { hex[raw[ri] >> 4], hex[raw[ri] & 0x0FU], ' ', '\0' };
                        ns_uart_puts(hx);
                    }
                }
                ns_uart_puts("\r\n");
            }
        }
    }
}

int main(void) {
    ns_board_force_safe_io();
    SYST_CSR_REG = 0UL;
    SYST_RVR_REG = 64000UL - 1UL;
    SYST_CVR_REG = 0UL;
    /* SysTick PRI_15 = 0xC0, PendSV PRI_14 = 0xE0 (lowest, preemptible by USART10/UART7) */
    SCB_SHPR3_REG = (SCB_SHPR3_REG & 0x0000FFFFUL) | (0xC0UL << 24U) | (0xE0UL << 16U);
    SYST_CSR_REG = 0x07UL;

    ns_usart1_init();
    ns_uart7_init();
    mc02_rs485_rt_init();
    mc02_hi91_init();
    ns_tf_ring_init(&g_tf_ring);
    mc02_tf_init(ns_uart_puts);
    memset(&g_rc, 0, sizeof(g_rc));

    ns_config_init_stage07_baseline(&g_cfg);
    g_cfg.timeliness.passive_listen_stage = false;
    ns_diag_init(&g_diag, &g_cfg);
    ns_vmc_params_init_default(&g_params);
    ns_vmc_state_init(&g_state);
    ns_hi91_imu_init(&g_hi_imu_st);
    ns_dual_imu_init(&g_dual_imu_st);
    ns_gimbal_yaw_init(&g_gimbal_yaw);
    ns_feeder_init(&g_feeder);

    {
        uint8_t aid = 0U, gid = 0U;
        bool bmi_ok = ns_mc02_bmi088_init();
        Mc02LogInit();
        ns_mc02_bmi088_get_ids(&aid, &gid);
        (void)ns_fdcan1_init_normal_1mbps();
        ns_iwdg_init_100ms();
        ns_uart_puts("[NS-VMC-LQR] HOLD-01+GIMBAL ready bmi=");
        ns_uart_put_i32(bmi_ok ? 1 : 0);
        ns_uart_puts(" aid="); ns_uart_put_i32((int32_t)aid);
        ns_uart_puts(" gid="); ns_uart_put_i32((int32_t)gid);
        ns_uart_puts("\r\n");
    }

    g_next_ctrl_ms = g_ns_systick_ms + 2UL;
    g_ctrl_armed = true;

    for (;;) {
        uint8_t cmd = g_tf_cmd;
        if (cmd != 0U) {
            g_tf_cmd = 0U;
        }
        Mc02ClockPoll();
        mc02_tf_service(g_ns_systick_ms, g_ctrl_mode_latest, &g_tf_ring, cmd);
        __asm volatile("nop");
    }
}
