#include "board.h"

/* DM-MC02-H7 rev. 240124, P13: PE7 only. PE8 and 5V_EN are untouched. */
enum { QUEUE_SIZE = 512, QUEUE_MASK = QUEUE_SIZE - 1, BYTE_BUDGET = 128 };
typedef struct { uint32_t ms; uint8_t byte; } RxByte;
static RxByte queue[QUEUE_SIZE];
static volatile uint32_t head, tail, errors, drops;
static UART_HandleTypeDef port;

int elrs_uart_start(void) {
    __HAL_RCC_UART7_CLK_ENABLE();
    GPIO_InitTypeDef pin = {
        .Pin = GPIO_PIN_7, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF7_UART7
    };
    HAL_GPIO_Init(GPIOE, &pin);
    port.Instance = UART7;
    port.Init.BaudRate = 420000;
    port.Init.WordLength = UART_WORDLENGTH_8B;
    port.Init.StopBits = UART_STOPBITS_1;
    port.Init.Parity = UART_PARITY_NONE;
    port.Init.Mode = UART_MODE_RX;
    port.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    port.Init.OverSampling = UART_OVERSAMPLING_16;
    port.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    diag.elrs.data.baud = port.Init.BaudRate;
    if (HAL_UART_Init(&port) != HAL_OK ||
        (UART7->CR1 & (USART_CR1_TE | USART_CR1_RE)) != USART_CR1_RE) return 0;
    UART7->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
    SET_BIT(UART7->CR3, USART_CR3_EIE);
    SET_BIT(UART7->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(UART7_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    diag.elrs.data.uart_ready = 1;
    return 1;
}

/* Single producer. Timestamp here so a stalled main loop cannot refresh old RC. */
void UART7_IRQHandler(void) {
    uint32_t flags = UART7->ISR;
    if (flags & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
        UART7->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
        if (flags & USART_ISR_RXNE_RXFNE) (void)UART7->RDR;
        ++errors;
        return;
    }
    if (!(flags & USART_ISR_RXNE_RXFNE)) return;
    uint8_t byte = (uint8_t)UART7->RDR;
    uint32_t pos = head;
    if (pos - tail >= QUEUE_SIZE) {
        ++drops;
        return;
    }
    queue[pos & QUEUE_MASK] = (RxByte){HAL_GetTick(), byte};
    __DMB();
    head = pos + 1u;
}

void elrs_poll(void) {
    NsElrs *s = &diag.elrs;
    for (unsigned i = 0; i < BYTE_BUDGET; ++i) {
        uint32_t end = head;
        __DMB();
        uint32_t bad = errors, lost = drops;
        if (bad != s->data.uart_errors || lost != s->data.dropped) {
            s->data.uart_errors = bad;
            s->data.dropped = lost;
            tail = end;
            ns_elrs_discontinuity(s);
            return;
        }
        if (tail == end) return;
        RxByte b = queue[tail & QUEUE_MASK];
        __DMB();
        ++tail;
        ns_elrs_byte(s, b.byte, b.ms);
    }
}
