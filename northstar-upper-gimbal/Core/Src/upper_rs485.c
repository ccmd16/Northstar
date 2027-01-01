#include "upper_rs485.h"

#include <string.h>

#define URS_RX_MASK 127U
#define URS_TX_MASK 63U

static UART_HandleTypeDef     huart2_rs485;
static volatile uint8_t       g_rx_ring[URS_RX_MASK + 1U];
static volatile uint8_t       g_rx_head = 0U;
static volatile uint8_t       g_rx_tail = 0U;

static volatile uint8_t       g_tx_ring[URS_TX_MASK + 1U];
static volatile uint8_t       g_tx_head = 0U;
static volatile uint8_t       g_tx_tail = 0U;

static ns_rs485_parser_t      g_parser;
static uint32_t               g_last_rx_ms = 0U;
static uint8_t                g_seen_master = 0U;
static volatile uint32_t      g_hw_rx_err = 0U;
static uint32_t               g_tx_count = 0U;

void UpperRs485_Init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    GPIO_InitTypeDef gpio = {0};

    ns_rs485_parser_init(&g_parser);
    g_rx_head = g_rx_tail = 0U;
    g_tx_head = g_tx_tail = 0U;
    g_last_rx_ms = 0U;
    g_seen_master = 0U;
    g_hw_rx_err = 0U;
    g_tx_count = 0U;

    pclk.PeriphClockSelection  = RCC_PERIPHCLK_USART2;
    pclk.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    (void)HAL_RCCEx_PeriphCLKConfig(&pclk);

    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* MC02 P4 RS485: PD4=DE (AF7), PD5=TX (AF7), PD6=RX (AF7) */
    gpio.Pin       = GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);

    gpio.Pin       = GPIO_PIN_6;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);

    huart2_rs485.Instance                    = USART2;
    huart2_rs485.Init.BaudRate               = 921600U;
    huart2_rs485.Init.WordLength             = UART_WORDLENGTH_8B;
    huart2_rs485.Init.StopBits               = UART_STOPBITS_1;
    huart2_rs485.Init.Parity                 = UART_PARITY_NONE;
    huart2_rs485.Init.Mode                   = UART_MODE_TX_RX;
    huart2_rs485.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    huart2_rs485.Init.OverSampling           = UART_OVERSAMPLING_16;
    huart2_rs485.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2_rs485.Init.ClockPrescaler         = UART_PRESCALER_DIV1;
    huart2_rs485.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    (void)HAL_RS485Ex_Init(&huart2_rs485, UART_DE_POLARITY_HIGH, 2U, 2U);
    (void)HAL_UARTEx_EnableFifoMode(&huart2_rs485);

    /* Direct lightweight register IRQ handling for minimal latency */
    USART2->ICR = 0xFFFFFFFFUL;
    SET_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);

    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void UpperRs485_IrqHandler(void)
{
    uint32_t isr = USART2->ISR;
    if ((isr & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) != 0UL) {
        USART2->ICR = (USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF);
        g_hw_rx_err++;
    }
    while ((USART2->ISR & USART_ISR_RXNE_RXFNE) != 0UL) {
        uint8_t b = (uint8_t)(USART2->RDR & 0xFFUL);
        uint8_t next = (uint8_t)((g_rx_head + 1U) & URS_RX_MASK);
        if (next != g_rx_tail) {
            g_rx_ring[g_rx_head] = b;
            g_rx_head = next;
        } else {
            g_hw_rx_err++;
        }
    }
    if ((USART2->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0UL) {
        while (g_tx_tail != g_tx_head && ((USART2->ISR & USART_ISR_TXE_TXFNF) != 0UL)) {
            USART2->TDR = g_tx_ring[g_tx_tail];
            g_tx_tail = (uint8_t)((g_tx_tail + 1U) & URS_TX_MASK);
        }
        if (g_tx_tail == g_tx_head) {
            CLEAR_BIT(USART2->CR1, USART_CR1_TXEIE_TXFNFIE);
        }
    }
}

int UpperRs485_Poll(uint32_t now_ms, ns_rs485_master_msg_t *out_master)
{
    int got_any = 0;
    ns_rs485_master_msg_t msg;

    while (g_rx_tail != g_rx_head) {
        uint8_t b = g_rx_ring[g_rx_tail];
        g_rx_tail = (uint8_t)((g_rx_tail + 1U) & URS_RX_MASK);
        if (ns_rs485_parser_feed(&g_parser, b, now_ms, &msg, NULL) == NS_RS485_TYPE_MASTER) {
            if (out_master != NULL) {
                *out_master = msg;
            }
            g_last_rx_ms  = now_ms;
            g_seen_master = 1U;
            got_any       = 1;
        }
    }
    return got_any;
}

int UpperRs485_SendSlave(const ns_rs485_slave_msg_t *msg)
{
    uint8_t wire[NS_RS485_SLAVE_SIZE];
    if (msg == NULL) {
        return 0;
    }
    ns_rs485_encode_slave(msg, wire);

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (g_tx_tail != g_tx_head) {
        __set_PRIMASK(mask);
        return 0;
    }
    for (unsigned i = 0U; i < NS_RS485_SLAVE_SIZE; ++i) {
        g_tx_ring[g_tx_head] = wire[i];
        g_tx_head = (uint8_t)((g_tx_head + 1U) & URS_TX_MASK);
    }
    while (g_tx_tail != g_tx_head && ((USART2->ISR & USART_ISR_TXE_TXFNF) != 0UL)) {
        USART2->TDR = g_tx_ring[g_tx_tail];
        g_tx_tail = (uint8_t)((g_tx_tail + 1U) & URS_TX_MASK);
    }
    if (g_tx_tail != g_tx_head) {
        SET_BIT(USART2->CR1, USART_CR1_TXEIE_TXFNFIE);
    }
    __set_PRIMASK(mask);

    g_tx_count++;
    return 1;
}

int UpperRs485_IsOnline(uint32_t now_ms)
{
    return g_seen_master && ((now_ms - g_last_rx_ms) < NS_RS485_LINK_TIMEOUT_MS);
}

uint32_t UpperRs485_RxOkCount(void)
{
    return g_parser.rx_ok_count;
}

uint32_t UpperRs485_RxErrCount(void)
{
    return g_parser.rx_crc_err + g_parser.rx_bad_frame + g_hw_rx_err;
}

uint32_t UpperRs485_TxCount(void)
{
    return g_tx_count;
}
