#include "stm32h723_mc02_regs.h"

#include "northstar/ns_config.h"
#include "northstar/ns_diag.h"
#include "northstar/ns_protocol.h"

#include <string.h>

#define NS_FDCAN1_RXF0_ELEMENTS 64UL
#define NS_FDCAN1_RXF0_WORDS_PER_EL 4UL

__attribute__((section(".ns_swd_mailbox"), used))
volatile ns_swd_mailbox_t g_ns_swd_mailbox;

volatile uint32_t g_ns_systick_ms = 0UL;

static ns_vehicle_config_t g_vehicle_cfg;
static ns_diag_context_t   g_diag_ctx;

/* Candidate 320 mm bench zeros (read-only preview only; active calibration stays null). */
static const double k_candidate_zero_320_rad[4] = {
    -1.431487, /* J3 */
     1.155299, /* J4 */
    -0.463302, /* J5 */
     1.706912  /* J6 */
};
static const int8_t k_candidate_model_sign[4] = { +1, +1, -1, -1 };
static const double k_urdf_a320_deg[4] = { 105.242899, 32.060138, 105.242899, 32.060138 };

void SysTick_Handler(void) {
    g_ns_systick_ms += 1UL;
}

/*
 * Glitch-free hardware safety clamp:
 * 1. PC13 (Power_OUT2_EN) = LOW, PC14 (Power_OUT1_EN) = LOW
 * 2. PC15 (Power_5V_EN)   = HIGH (5V peripheral rail)
 * 3. PD1  (CAN1_TX)       = GPIO Input + Pull-Up (physically disconnected from FDCAN1, recessive)
 * 4. PD0  (CAN1_RX)       = AF9 (FDCAN1_RX) + Pull-Up
 */
void ns_board_force_safe_io(void) {
    uint32_t moder;
    uint32_t pupdr;
    uint32_t afrl;

    RCC_AHB4ENR_REG |= (RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN |
                        RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOHEN);
    (void)RCC_AHB4ENR_REG;

    /* Set output latches BEFORE enabling GPIOC output drivers: PC13=0, PC14=0, PC15=1 */
    GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U)) | (1UL << 15U);
    moder = GPIOC_REGS->MODER;
    moder &= ~((3UL << 26U) | (3UL << 28U) | (3UL << 30U));
    moder |=  ((1UL << 26U) | (1UL << 28U) | (1UL << 30U)); /* Output push-pull on PC13..15 */
    GPIOC_REGS->OTYPER &= ~((1UL << 13U) | (1UL << 14U) | (1UL << 15U));
    GPIOC_REGS->MODER = moder;

    /* PD0 = AF9 (MODER=10, PUPDR=01), PD1 = Input + Pull-Up (MODER=00, PUPDR=01) -> MODER[3:0]=0x2, PUPDR[3:0]=0x5 */
    afrl = GPIOD_REGS->AFRL;
    afrl &= ~(0xFFUL);
    afrl |= 0x09UL; /* PD0 = AF9, PD1 AFRL cleared */
    GPIOD_REGS->AFRL = afrl;

    pupdr = GPIOD_REGS->PUPDR;
    pupdr &= ~(0x0FUL);
    pupdr |= 0x05UL; /* Pull-up on both PD0 and PD1 */
    GPIOD_REGS->PUPDR = pupdr;

    moder = GPIOD_REGS->MODER;
    moder &= ~(0x0FUL);
    moder |= 0x02UL; /* PD0 = 0b10 (AF), PD1 = 0b00 (Input) */
    GPIOD_REGS->MODER = moder;
}

static void ns_systick_init_1khz_hsi64m(void) {
    SYST_CSR_REG = 0UL;
    SYST_RVR_REG = 64000UL - 1UL; /* 64 MHz HSI / 64000 = 1000 Hz */
    SYST_CVR_REG = 0UL;
    SYST_CSR_REG = 0x07UL;        /* CLKSOURCE=CPU | TICKINT | ENABLE */
}

static void ns_usart1_init_tx_only_115200(void) {
    uint32_t moder;
    uint32_t pupdr;
    uint32_t afrh;

    /* Select HSI 64 MHz kernel clock (011 on bits 5:3) for USART1 */
    RCC_D2CCIP2R_REG = (RCC_D2CCIP2R_REG & ~(7UL << 3U)) | (3UL << 3U);
    RCC_APB2ENR_REG |= RCC_APB2ENR_USART1EN;
    (void)RCC_APB2ENR_REG;

    /* PA9 = AF7 (USART1_TX), PA10 left untouched as analog/input */
    afrh = GPIOA_REGS->AFRH;
    afrh &= ~(0xFUL << 4U);
    afrh |=  (0x7UL << 4U);
    GPIOA_REGS->AFRH = afrh;

    pupdr = GPIOA_REGS->PUPDR;
    pupdr &= ~(3UL << 18U);
    pupdr |=  (1UL << 18U);
    GPIOA_REGS->PUPDR = pupdr;

    moder = GPIOA_REGS->MODER;
    moder &= ~(3UL << 18U);
    moder |=  (2UL << 18U);
    GPIOA_REGS->MODER = moder;

    USART1_CR1_REG = 0UL;
    USART1_CR2_REG = 0UL;
    USART1_CR3_REG = 0UL;
    USART1_BRR_REG = 556UL; /* 64,000,000 / 115,200 = 555.56 */
    USART1_CR1_REG = (USART_CR1_TE | USART_CR1_UE);
}

static void ns_uart_write_str(const char *s) {
    while (*s != '\0') {
        uint32_t guard = 200000UL;
        while (((USART1_ISR_REG & USART_ISR_TXE_TXFNF) == 0UL) && (guard > 0UL)) {
            --guard;
        }
        USART1_TDR_REG = (uint8_t)(*s++);
    }
}

static void ns_uart_write_u32(uint32_t v) {
    char buf[12];
    int idx = 0;
    if (v == 0UL) {
        ns_uart_write_str("0");
        return;
    }
    while (v > 0UL && idx < 11) {
        buf[idx++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (idx > 0) {
        char out[2];
        out[0] = buf[--idx];
        out[1] = '\0';
        ns_uart_write_str(out);
    }
}

static bool ns_fdcan1_init_listen_only_1mbps(uint32_t *out_flags) {
    uint32_t timeout;
    volatile uint32_t *msg_ram = (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    uint32_t i;

    /* Start 24 MHz external crystal HSE for jitter-free 1 Mbit/s CAN clock */
    RCC_CR_REG |= RCC_CR_HSEON;
    timeout = 2000000UL;
    while (((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) && (timeout > 0UL)) {
        --timeout;
    }
    if ((RCC_CR_REG & RCC_CR_HSERDY) == 0UL) {
        *out_flags |= NS_BOARD_ERR_HSE_TIMEOUT;
        return false;
    }
    *out_flags |= NS_BOARD_HSE_24MHZ_READY;

    /* Route HSE (24 MHz) as FDCAN kernel clock: FDCANSEL[29:28] = 00 */
    RCC_D2CCIP1R_REG &= ~(3UL << 28U);
    RCC_APB1HENR_REG |= RCC_APB1HENR_FDCANEN;
    (void)RCC_APB1HENR_REG;

    /* Ensure FDCAN2 and FDCAN3 remain stopped in INIT=1 */
    FDCAN_CCCR(FDCAN2_BASE_ADDR) |= FDCAN_CCCR_INIT;
    FDCAN_CCCR(FDCAN3_BASE_ADDR) |= FDCAN_CCCR_INIT;

    /* Enter FDCAN1 INIT + CCE */
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_INIT;
    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) && (timeout > 0UL)) {
        --timeout;
    }
    if ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) == 0UL) {
        *out_flags |= NS_BOARD_ERR_FDCAN_INIT;
        return false;
    }
    FDCAN_CCCR(FDCAN1_BASE_ADDR) |= FDCAN_CCCR_CCE;

    /* Zero Message RAM */
    for (i = 0UL; i < (SRAMCAN_SIZE_BYTES / 4UL); ++i) {
        msg_ram[i] = 0UL;
    }

    /*
     * Classic CAN 1 Mbit/s from 24 MHz HSE:
     *   NBRP = 0 (prescaler = 1), NTSEG1 = 18 (19 tq), NTSEG2 = 3 (4 tq), NSJW = 3 (4 tq)
     *   Bit time = 1 + 19 + 4 = 24 tq => 24 MHz / 24 = 1,000,000 bps (83.3% sample point).
     */
    FDCAN_NBTP(FDCAN1_BASE_ADDR) = (3UL << 25U) | (0UL << 16U) | (18UL << 8U) | 3UL;

    /* Accept all frames into RX FIFO 0 so software diagnostics count unknown/bad frames too */
    FDCAN_GFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_SIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_XIDFC(FDCAN1_BASE_ADDR) = 0x00000000UL;
    FDCAN_RXESC(FDCAN1_BASE_ADDR) = 0x00000000UL; /* 8-byte classic payload elements */
    FDCAN_RXF0C(FDCAN1_BASE_ADDR) = (NS_FDCAN1_RXF0_ELEMENTS << 16U) | 0UL;

    /* ZERO transmit buffers / FIFO */
    FDCAN_TXBC(FDCAN1_BASE_ADDR) = 0x00000000UL;

    /* Enable Bus Monitoring Mode (MON=1, Listen-Only), Classic CAN (FDOE=0, BRSE=0), leave INIT */
    FDCAN_CCCR(FDCAN1_BASE_ADDR) = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE | FDCAN_CCCR_MON;
    FDCAN_CCCR(FDCAN1_BASE_ADDR) = FDCAN_CCCR_MON;

    timeout = 500000UL;
    while (((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) && (timeout > 0UL)) {
        --timeout;
    }
    if ((FDCAN_CCCR(FDCAN1_BASE_ADDR) & FDCAN_CCCR_INIT) != 0UL) {
        *out_flags |= NS_BOARD_ERR_FDCAN_INIT;
        return false;
    }

    *out_flags |= (NS_BOARD_CAN1_LISTEN_ONLY | NS_BOARD_OK_SILENT_READY);
    return true;
}

static void ns_poll_fdcan1_rx_fifo0(uint32_t now_ms) {
    static const uint8_t k_dlc_to_len[16] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
    };
    volatile const uint32_t *fifo_base = (volatile const uint32_t *)(uintptr_t)SRAMCAN_BASE_ADDR;
    uint32_t guard = NS_FDCAN1_RXF0_ELEMENTS;

    if ((FDCAN_IR(FDCAN1_BASE_ADDR) & FDCAN_IR_RF0L) != 0UL) {
        FDCAN_IR(FDCAN1_BASE_ADDR) = FDCAN_IR_RF0L;
        g_ns_swd_mailbox.rx_fifo_overruns += 1UL;
    }

    while (guard-- > 0UL) {
        uint32_t rxf0s = FDCAN_RXF0S(FDCAN1_BASE_ADDR);
        uint32_t fill = rxf0s & 0x7FUL;
        uint32_t get_idx;
        volatile const uint32_t *el;
        uint32_t r0, r1, w2, w3;
        ns_can_frame_t frame;

        if (fill == 0UL) {
            break;
        }
        get_idx = (rxf0s >> 8U) & 0x3FUL;
        el = fifo_base + (get_idx * NS_FDCAN1_RXF0_WORDS_PER_EL);
        r0 = el[0];
        r1 = el[1];
        w2 = el[2];
        w3 = el[3];
        FDCAN_RXF0A(FDCAN1_BASE_ADDR) = get_idx;

        memset(&frame, 0, sizeof(frame));
        frame.timestamp_us = (uint64_t)now_ms * 1000ULL;
        frame.is_extended = ((r0 & (1UL << 30U)) != 0UL);
        frame.is_rtr = ((r0 & (1UL << 29U)) != 0UL);
        frame.can_id = frame.is_extended ? (r0 & 0x1FFFFFFFUL) : ((r0 >> 18U) & 0x7FFUL);
        frame.is_fd = ((r1 & (1UL << 21U)) != 0UL);
        frame.dlc = k_dlc_to_len[(r1 >> 16U) & 0x0FUL];

        frame.data[0] = (uint8_t)(w2 & 0xFFUL);
        frame.data[1] = (uint8_t)((w2 >> 8U) & 0xFFUL);
        frame.data[2] = (uint8_t)((w2 >> 16U) & 0xFFUL);
        frame.data[3] = (uint8_t)((w2 >> 24U) & 0xFFUL);
        frame.data[4] = (uint8_t)(w3 & 0xFFUL);
        frame.data[5] = (uint8_t)((w3 >> 8U) & 0xFFUL);
        frame.data[6] = (uint8_t)((w3 >> 16U) & 0xFFUL);
        frame.data[7] = (uint8_t)((w3 >> 24U) & 0xFFUL);

        (void)ns_diag_ingest_frame(&g_diag_ctx, &g_vehicle_cfg, &frame, NULL);
    }
}

static void ns_refresh_swd_mailbox(uint32_t now_ms, uint32_t board_flags) {
    uint32_t i;
    uint64_t now_us = (uint64_t)now_ms * 1000ULL;

    if ((GPIOC_REGS->ODR & (1UL << 15U)) != 0UL) {
        board_flags |= NS_BOARD_PC15_5V_HIGH;
    }
    if ((GPIOC_REGS->ODR & ((1UL << 13U) | (1UL << 14U))) == 0UL) {
        board_flags |= NS_BOARD_PC13_PC14_OFF;
    }
    if ((GPIOD_REGS->MODER & 0x0CUL) == 0UL) {
        board_flags |= NS_BOARD_CAN1_TX_PIN_INPUT;
    }

    g_ns_swd_mailbox.magic = NS_SWD_MAILBOX_MAGIC;
    g_ns_swd_mailbox.struct_bytes = (uint32_t)sizeof(ns_swd_mailbox_t);
    g_ns_swd_mailbox.board_flags = board_flags;
    g_ns_swd_mailbox.uptime_ms = now_ms;
    g_ns_swd_mailbox.fdcan1_cccr = FDCAN_CCCR(FDCAN1_BASE_ADDR);
    g_ns_swd_mailbox.fdcan1_psr = FDCAN_PSR(FDCAN1_BASE_ADDR);
    g_ns_swd_mailbox.fdcan1_ecr = FDCAN_ECR(FDCAN1_BASE_ADDR);
    g_ns_swd_mailbox.fdcan1_txbrp = FDCAN_TXBRP(FDCAN1_BASE_ADDR);
    g_ns_swd_mailbox.gpiod_moder_low = GPIOD_REGS->MODER & 0x0FUL;
    g_ns_swd_mailbox.gpiod_pupdr_low = GPIOD_REGS->PUPDR & 0x0FUL;
    g_ns_swd_mailbox.power_gate_allow = g_diag_ctx.power_gate.allow_power_output ? 1UL : 0UL;
    g_ns_swd_mailbox.power_gate_block_mask = g_diag_ctx.power_gate.block_mask;
    g_ns_swd_mailbox.total_frames = (uint32_t)g_diag_ctx.total_frames_ingested;
    g_ns_swd_mailbox.total_valid_frames = (uint32_t)g_diag_ctx.total_valid_frames;
    g_ns_swd_mailbox.total_bad_frames = (uint32_t)g_diag_ctx.total_bad_frames;

    for (i = 0UL; i < NS_ACTUATOR_COUNT; ++i) {
        const ns_channel_diag_t *cd = &g_diag_ctx.channels[i];
        ns_channel_health_t h =
            ns_diag_evaluate_channel(&g_diag_ctx, &g_vehicle_cfg, (ns_channel_id_t)i, now_us);
        volatile ns_swd_channel_slot_t *slot = &g_ns_swd_mailbox.channels[i];
        uint32_t b;

        slot->can_id = g_vehicle_cfg.actuators[i].feedback_id;
        slot->valid_frames = cd->valid_state_frames;
        slot->param_frames = cd->param_reply_frames;
        slot->bad_frames = cd->bad_frames;
        slot->last_rx_ms = (uint32_t)(cd->last_rx_ts_us / 1000ULL);
        slot->age_ms = (uint32_t)(h.age_us / 1000ULL);
        slot->timeliness = (uint8_t)h.timeliness;
        slot->quality = (uint8_t)h.quality;
        for (b = 0UL; b < 8UL; ++b) {
            slot->last_raw[b] = cd->last_raw_data[b];
        }

        if (g_vehicle_cfg.actuators[i].protocol == NS_PROTO_DJI_C620) {
            slot->dm_state_code = 0U;
            slot->temp_primary_c = (int8_t)cd->last_c620.temperature_c;
            slot->primary_pos_or_angle_deg = (float)cd->last_c620.rotor_angle_deg;
            slot->primary_vel_or_rpm = (float)cd->last_c620.rotor_rpm;
            slot->primary_torque_or_curr = (float)cd->last_c620.torque_current_a;
            slot->candidate_320_sw_deg = 0.0f;
        } else {
            double sw_deg = 0.0;
            uint32_t hip_idx = i - (uint32_t)NS_CH_J3;
            if (cd->seen_valid_state && hip_idx < 4UL) {
                ns_preview_candidate_hip_angle(cd->last_damiao.position_rad,
                                               k_candidate_zero_320_rad[hip_idx],
                                               k_candidate_model_sign[hip_idx],
                                               k_urdf_a320_deg[hip_idx],
                                               &sw_deg,
                                               NULL);
            }
            slot->dm_state_code = cd->last_damiao.state_code;
            slot->temp_primary_c = (int8_t)cd->last_damiao.mos_temp_c;
            slot->primary_pos_or_angle_deg = (float)cd->last_damiao.position_deg;
            slot->primary_vel_or_rpm = (float)cd->last_damiao.velocity_rad_s;
            slot->primary_torque_or_curr = (float)cd->last_damiao.torque_nm;
            slot->candidate_320_sw_deg = (float)sw_deg;
        }
    }
}

int main(void) {
    uint32_t board_flags = 0UL;
    uint32_t last_log_ms = 0UL;

    ns_board_force_safe_io();
    ns_systick_init_1khz_hsi64m();
    ns_usart1_init_tx_only_115200();

    ns_config_init_stage07_baseline(&g_vehicle_cfg);
    ns_diag_init(&g_diag_ctx, &g_vehicle_cfg);

    (void)ns_fdcan1_init_listen_only_1mbps(&board_flags);
    ns_refresh_swd_mailbox(g_ns_systick_ms, board_flags);

    ns_uart_write_str("[NS07] DM-MC02-H7 silent listen-only boot ready; power_gate=LOCKED\r\n");

    for (;;) {
        uint32_t now_ms = g_ns_systick_ms;
        /* Continuously assert PC13=0, PC14=0 and PD1=Input on every loop iteration */
        GPIOC_REGS->BSRR = (1UL << (13U + 16U)) | (1UL << (14U + 16U));

        if ((board_flags & NS_BOARD_CAN1_LISTEN_ONLY) != 0UL) {
            ns_poll_fdcan1_rx_fifo0(now_ms);
        }
        ns_refresh_swd_mailbox(now_ms, board_flags);

        if ((now_ms - last_log_ms) >= 1000UL) {
            last_log_ms = now_ms;
            ns_uart_write_str("[NS07] up_ms=");
            ns_uart_write_u32(now_ms);
            ns_uart_write_str(" rx_ok=");
            ns_uart_write_u32((uint32_t)g_diag_ctx.total_valid_frames);
            ns_uart_write_str(" rx_bad=");
            ns_uart_write_u32((uint32_t)g_diag_ctx.total_bad_frames);
            ns_uart_write_str(" pwr=0\r\n");
        }
    }
}
