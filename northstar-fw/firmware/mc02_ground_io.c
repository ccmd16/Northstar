#include "mc02_ground_io.h"

#include "stm32h723xx.h"

enum { CLOCK_MHZ = 64, CAN_RX_COUNT = 32, CAN_TX_WORD = CAN_RX_COUNT * 4 };
static volatile uint32_t uptime_ms;
static uint32_t gyro_poll_cycles, gyro_sample_cycles, gyro_consumed_cycles;
static float gyro_sample[3];
static bool gyro_sample_seen;
static volatile uint32_t *const can_ram = (volatile uint32_t *)SRAMCAN_BASE;

static void gpio_mode(GPIO_TypeDef *port, unsigned pin, unsigned mode, unsigned pull, unsigned af) {
    const unsigned af_shift = 4u * (pin % 8u);
    const unsigned shift = 2u * pin;
    port->AFR[pin / 8u] = (port->AFR[pin / 8u] & ~(15u << af_shift)) | (af << af_shift);
    port->PUPDR = (port->PUPDR & ~(3u << shift)) | (pull << shift);
    port->OSPEEDR |= 2u << shift;
    port->OTYPER &= ~(1u << pin);
    port->MODER = (port->MODER & ~(3u << shift)) | (mode << shift);
}

void ns_board_force_safe_io(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN;
    (void)RCC->AHB4ENR;
    GPIOC->BSRR = (1u << (13 + 16)) | (1u << (14 + 16)) | (1u << 15);
    gpio_mode(GPIOC, 13, 1, 0, 0);
    gpio_mode(GPIOC, 14, 1, 0, 0);
    gpio_mode(GPIOC, 15, 1, 0, 0);
    gpio_mode(GPIOD, 1, 0, 1, 0);
    gpio_mode(GPIOD, 0, 2, 1, 9);
}

void SysTick_Handler(void) {
    ++uptime_ms;
}

void mc02_clock_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    *(__IO uint32_t *)0xe0001fb0u = 0xc5acce55u; /* DWT lock access register */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    SysTick->LOAD = CLOCK_MHZ * 1000u - 1u;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

uint32_t mc02_cycles(void) {
    return DWT->CYCCNT;
}
uint32_t mc02_uptime_ms(void) {
    return uptime_ms;
}

static bool wait_bits(volatile const uint32_t *reg, uint32_t mask, uint32_t expected, uint32_t timeout_us) {
    const uint32_t begin = mc02_cycles();
    while ((*reg & mask) != expected) {
        if (mc02_cycles() - begin >= CLOCK_MHZ * timeout_us)
            return false;
    }
    return true;
}

static void wait_us(uint32_t us) {
    const uint32_t begin = mc02_cycles();
    while (mc02_cycles() - begin < CLOCK_MHZ * us) {
    }
}

bool mc02_watchdog_start(void) {
    RCC->CSR |= RCC_CSR_LSION;
    if (!wait_bits(&RCC->CSR, RCC_CSR_LSIRDY, RCC_CSR_LSIRDY, 20000))
        return false;
    IWDG1->KR = 0xccccu;
    IWDG1->KR = 0x5555u;
    /* Use the board's verified /4 prescaler and 800 LSI ticks (~100 ms). */
    IWDG1->PR = 0u;
    IWDG1->RLR = 799u;
    if (!wait_bits(&IWDG1->SR, IWDG_SR_RVU | IWDG_SR_PVU, 0, 45000))
        return false;
    mc02_watchdog_feed();
    return true;
}

void mc02_watchdog_feed(void) {
    IWDG1->KR = 0xaaaau;
}

void mc02_rc_init(void) {
    /* The installed ELRS harness uses UART7 PE7/PE8 at 420000 8N1. */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;
    gpio_mode(GPIOE, 7, 2, 1, 7);
    gpio_mode(GPIOE, 8, 2, 0, 7);
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART28SEL; /* 64 MHz PCLK1 at reset */
    RCC->APB1LENR |= RCC_APB1LENR_UART7EN;
    (void)RCC->APB1LENR;
    UART7->CR1 = 0;
    UART7->CR2 = 0;
    UART7->CR3 = 0;
    UART7->BRR = 152u; /* 64 MHz / 420000 baud */
    UART7->CR1 = USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
}

void mc02_rc_read(ns_ground_radio_t *radio) {
    const uint32_t errors = USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE;
    for (unsigned i = 0; i < 64u; ++i) {
        const uint32_t irq = UART7->ISR;
        if (irq & errors) {
            UART7->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
            UART7->RQR = USART_RQR_RXFRQ;
            ns_ground_radio_error(radio);
            return;
        }
        if (!(irq & USART_ISR_RXNE_RXFNE))
            return;
        ns_ground_radio_byte(radio, (uint8_t)UART7->RDR, mc02_uptime_ms());
    }
}

bool mc02_can_init(void) {
    RCC->CR |= RCC_CR_HSEON;
    if (!wait_bits(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 20000))
        return false;
    RCC->D2CCIP1R &= ~RCC_D2CCIP1R_FDCANSEL;
    RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
    (void)RCC->APB1HENR;
    FDCAN2->CCCR |= FDCAN_CCCR_INIT;
    FDCAN3->CCCR |= FDCAN_CCCR_INIT;
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    if (!wait_bits(&FDCAN1->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT, 500))
        return false;
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    /* Classical CAN, 1 Mbit/s from the board's 24 MHz HSE, sample point 83.3%. */
    FDCAN1->NBTP = (3u << 25) | (18u << 8) | 3u;
    FDCAN1->GFC = FDCAN_GFC_RRFE | FDCAN_GFC_RRFS | (2u << FDCAN_GFC_ANFE_Pos);
    FDCAN1->SIDFC = 0;
    FDCAN1->XIDFC = 0;
    FDCAN1->RXESC = 0;
    FDCAN1->RXF0C = CAN_RX_COUNT << FDCAN_RXF0C_F0S_Pos;
    FDCAN1->TXESC = 0;
    for (unsigned i = 0; i < CAN_TX_WORD + 4u; ++i)
        can_ram[i] = 0;
    /* The TX buffer is allocated only after an explicit arm request. */
    FDCAN1->TXBC = 0;
    FDCAN1->IR = 0xffffffffu;
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE | FDCAN_CCCR_MON | FDCAN_CCCR_DAR;
    FDCAN1->CCCR = FDCAN_CCCR_MON | FDCAN_CCCR_DAR;
    return wait_bits(&FDCAN1->CCCR, FDCAN_CCCR_INIT, 0, 500);
}

bool mc02_can_connect(void) {
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    if (!wait_bits(&FDCAN1->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT, 500))
        return false;
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    /* Use CAN arbitration retries within each frame's software deadline (STM32H72xx ES0491). */
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    FDCAN1->TXBC = (1u << FDCAN_TXBC_NDTB_Pos) | (CAN_TX_WORD << FDCAN_TXBC_TBSA_Pos);
    FDCAN1->TXBTIE = 1u;
    FDCAN1->TXBCIE = 1u;
    FDCAN1->IR = 0xffffffffu;
    FDCAN1->CCCR = 0;
    if (!wait_bits(&FDCAN1->CCCR, FDCAN_CCCR_INIT | FDCAN_CCCR_MON, 0, 500) || FDCAN1->TXBRP)
        return false;
    gpio_mode(GPIOD, 1, 2, 1, 9);
    return true;
}

void mc02_can_disconnect(void) {
    gpio_mode(GPIOD, 1, 0, 1, 0);
    FDCAN1->TXBCR = FDCAN1->TXBRP;
}

bool mc02_can_healthy(void) {
    return !(FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) && !(FDCAN1->IR & FDCAN_IR_RF0L);
}

bool mc02_can_read(ns_can_frame_t *frame) {
    const uint32_t status = FDCAN1->RXF0S;
    if (!(status & FDCAN_RXF0S_F0FL))
        return false;
    const uint32_t i = (status & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    volatile const uint32_t *element = can_ram + 4u * i;
    const uint32_t id = element[0], flags = element[1], lo = element[2], hi = element[3];
    FDCAN1->RXF0A = i;
    frame->timestamp_us = (uint64_t)mc02_uptime_ms() * 1000u;
    frame->is_extended = (id & (1u << 30)) != 0;
    frame->is_rtr = (id & (1u << 29)) != 0;
    frame->is_fd = (flags & (1u << 21)) != 0;
    frame->can_id = frame->is_extended ? id & 0x1fffffffu : (id >> 18) & 0x7ffu;
    frame->dlc = (uint8_t)((flags >> 16) & 0x0fu);
    for (unsigned j = 0; j < 4; ++j) {
        frame->data[j] = (uint8_t)(lo >> (8u * j));
        frame->data[4u + j] = (uint8_t)(hi >> (8u * j));
    }
    return true;
}

static bool wait_tx_event(uint32_t timeout_us) {
    const uint32_t start = mc02_cycles();
    while (!(FDCAN1->IR & (FDCAN_IR_TC | FDCAN_IR_TCF))) {
        if (mc02_cycles() - start >= timeout_us * CLOCK_MHZ)
            return false;
    }
    return true;
}

mc02_can_tx_result_t mc02_can_send(const ns_ground_frame_t *frame) {
    if (FDCAN1->TXBRP)
        return MC02_CAN_TX_FAULT;
    volatile uint32_t *element = can_ram + CAN_TX_WORD;
    element[0] = (uint32_t)frame->id << 18;
    element[1] = 8u << 16;
    for (unsigned i = 0; i < 2; ++i) {
        uint32_t value = 0;
        for (unsigned j = 0; j < 4; ++j)
            value |= (uint32_t)frame->data[i * 4u + j] << (8u * j);
        element[2u + i] = value;
    }
    __DMB();
    FDCAN1->IR = FDCAN_IR_TC | FDCAN_IR_TCF;
    FDCAN1->TXBAR = 1u;
    if (!wait_tx_event(420u)) {
        FDCAN1->TXBCR = 1u;
        if (!wait_tx_event(170u)) {
            mc02_can_disconnect();
            return MC02_CAN_TX_FAULT;
        }
    }
    return FDCAN1->TXBTO & 1u ? MC02_CAN_SENT : MC02_CAN_CANCELLED;
}

static bool spi_transfer(bool gyro, uint8_t addr, uint8_t *data, unsigned size, bool reading) {
    const unsigned offset = gyro ? 1u : 2u;
    const unsigned count = reading ? offset + size : 2u;
    const unsigned select = gyro ? 3u : 0u;
    bool success = true;
    SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_UDRC | SPI_IFCR_MODFC;
    SPI2->CR2 = count;
    SPI2->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
    GPIOC->BSRR = 1u << (select + 16u);
    SPI2->CR1 |= SPI_CR1_CSTART;
    for (unsigned i = 0; i < count; ++i) {
        if (!wait_bits(&SPI2->SR, SPI_SR_TXP, SPI_SR_TXP, 25)) {
            success = false;
            break;
        }
        const uint8_t value = i == 0 ? (uint8_t)(addr | (reading ? 0x80u : 0u)) : (reading ? 0u : data[0]);
        *(__IO uint8_t *)&SPI2->TXDR = value;
        if (!wait_bits(&SPI2->SR, SPI_SR_RXP, SPI_SR_RXP, 25)) {
            success = false;
            break;
        }
        const uint8_t received = *(__IO uint8_t *)&SPI2->RXDR;
        if (reading && i >= offset)
            data[i - offset] = received;
    }
    success = success && wait_bits(&SPI2->SR, SPI_SR_EOT, SPI_SR_EOT, 25);
    GPIOC->BSRR = 1u << select;
    SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
    SPI2->CR1 = SPI_CR1_SSI;
    wait_us(3);
    return success;
}

static bool bmi_write(bool gyro, uint8_t reg, uint8_t value) {
    if (!spi_transfer(gyro, reg, &value, 1, false))
        return false;
    wait_us(3000);
    uint8_t actual;
    return value == 0xb6u || (spi_transfer(gyro, reg, &actual, 1, true) && actual == value);
}

bool mc02_imu_init(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    (void)RCC->AHB4ENR;
    GPIOC->BSRR = (1u << 0) | (1u << 3);
    gpio_mode(GPIOC, 0, 1, 0, 0);
    gpio_mode(GPIOC, 3, 1, 0, 0);
    gpio_mode(GPIOB, 13, 2, 0, 5);
    gpio_mode(GPIOC, 1, 2, 0, 5);
    gpio_mode(GPIOC, 2, 2, 1, 5);
    /* SPI123 HSI/CSI/HSE peripheral clock mux: per_ck from HSI, /8 => 8 MHz. */
    RCC->D1CCIPR &= ~RCC_D1CCIPR_CKPERSEL;
    RCC->D2CCIP1R = (RCC->D2CCIP1R & ~RCC_D2CCIP1R_SPI123SEL) | RCC_D2CCIP1R_SPI123SEL_2;
    RCC->APB1LENR |= RCC_APB1LENR_SPI2EN;
    (void)RCC->APB1LENR;
    SPI2->CR1 = SPI_CR1_SSI;
    SPI2->CFG1 = (2u << SPI_CFG1_MBR_Pos) | 7u;
    SPI2->CFG2 = SPI_CFG2_MASTER | SPI_CFG2_CPHA | SPI_CFG2_CPOL | SPI_CFG2_SSM | SPI_CFG2_AFCNTR;
    uint8_t id;
    wait_us(40000);
    (void)spi_transfer(false, 0, &id, 1, true);
    if (!bmi_write(false, 0x7e, 0xb6) || !bmi_write(true, 0x14, 0xb6))
        return false;
    wait_us(80000);
    (void)spi_transfer(false, 0, &id, 1, true);
    return spi_transfer(false, 0, &id, 1, true) && id == 0x1e && spi_transfer(true, 0, &id, 1, true) &&
           id == 0x0f && bmi_write(false, 0x7d, 4) && bmi_write(false, 0x7c, 0) &&
           bmi_write(false, 0x41, 0) && bmi_write(false, 0x40, 0xab) && bmi_write(true, 0x0f, 0) &&
           bmi_write(true, 0x10, 0x82) && bmi_write(true, 0x11, 0) && bmi_write(true, 0x15, 0x80);
}

static bool imu_vector(bool gyro, float v[3]) {
    uint8_t ready, b[6];
    if (!spi_transfer(gyro, gyro ? 10u : 3u, &ready, 1, true) || !(ready & 0x80u) ||
        !spi_transfer(gyro, gyro ? 2u : 0x12u, b, sizeof(b), true))
        return false;
    int16_t raw[3];
    for (unsigned i = 0; i < 3; ++i) {
        raw[i] = (int16_t)(b[2 * i] | ((uint16_t)b[2 * i + 1] << 8));
        if (raw[i] <= -32760 || raw[i] >= 32760)
            return false;
    }
    const float factor = gyro ? 0.0010652644f : 3.0f / 32768.0f;
    /* This MC02's as-installed map from verified image: forward -Y, left +X, up +Z. */
    v[0] = -raw[1] * factor;
    v[1] = raw[0] * factor;
    v[2] = raw[2] * factor;
    return true;
}

void mc02_imu_poll(void) {
    /* BMI088 gyro DRDY clears after 280–400 us. Observe it between control ticks. */
    const uint32_t now = mc02_cycles();
    if (now - gyro_poll_cycles < 120u * CLOCK_MHZ)
        return;
    gyro_poll_cycles = now;
    if (!imu_vector(true, gyro_sample))
        return;
    gyro_sample_cycles = mc02_cycles();
    gyro_sample_seen = true;
}

bool mc02_imu_read(float acceleration_g[3], float rotation_rad_s[3]) {
    if (!gyro_sample_seen || gyro_sample_cycles == gyro_consumed_cycles ||
        mc02_cycles() - gyro_sample_cycles > 6000u * CLOCK_MHZ || !imu_vector(false, acceleration_g))
        return false;
    gyro_consumed_cycles = gyro_sample_cycles;
    for (unsigned i = 0; i < 3u; ++i)
        rotation_rad_s[i] = gyro_sample[i];
    return true;
}
