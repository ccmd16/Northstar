#include "rc_dbus.h"

#include <string.h>

UART_HandleTypeDef huart5;
volatile rc_dbus_state_t rc_dbus_state;

/* Double-frame buffer to validate exact 18-byte IDLE boundary frames */
static uint8_t rc_rx_buffer[RC_DBUS_FRAME_LENGTH * 2U];
static volatile uint8_t discard_until_idle;

static void rc_dbus_start_receive(void)
{
    if (HAL_UARTEx_ReceiveToIdle_IT(&huart5, rc_rx_buffer, sizeof(rc_rx_buffer)) != HAL_OK) {
        rc_dbus_state.restart_error_count++;
    }
}

uint8_t rc_dbus_init(void)
{
    RCC_PeriphCLKInitTypeDef peripheral_clock = {0};
    GPIO_InitTypeDef gpio = {0};

    memset((void *)&rc_dbus_state, 0, sizeof(rc_dbus_state));
    discard_until_idle = 0U;

    /* UART5 clock & PD2 AF8 RX pin, identical to sentry_plus_pro_max on MC02 */
    peripheral_clock.PeriphClockSelection = RCC_PERIPHCLK_UART5;
    peripheral_clock.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&peripheral_clock) != HAL_OK) {
        return 0U;
    }

    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOD, &gpio);

    huart5.Instance = UART5;
    huart5.Init.BaudRate = 100000U;
    huart5.Init.WordLength = UART_WORDLENGTH_9B;
    huart5.Init.StopBits = UART_STOPBITS_2;
    huart5.Init.Parity = UART_PARITY_EVEN;
    huart5.Init.Mode = UART_MODE_RX;
    huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart5.Init.OverSampling = UART_OVERSAMPLING_16;
    huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart5) != HAL_OK || HAL_UARTEx_DisableFifoMode(&huart5) != HAL_OK) {
        return 0U;
    }

    HAL_NVIC_SetPriority(UART5_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    rc_dbus_start_receive();
    return 1U;
}

void rc_dbus_sample(rc_dbus_state_t *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (huart5.RxState == HAL_UART_STATE_READY) {
        rc_dbus_start_receive();
    }
    uint32_t now_ms = HAL_GetTick();
    uint8_t online = (rc_dbus_state.online != 0U &&
                      (uint32_t)(now_ms - rc_dbus_state.last_frame_ms) <= RC_DBUS_TIMEOUT_MS);
    rc_dbus_state.online = online;
    *out = rc_dbus_state;
    __set_PRIMASK(mask);
}

int16_t rc_dbus_apply_deadband(int16_t value)
{
    if (value > RC_DBUS_CHANNEL_RANGE) {
        value = RC_DBUS_CHANNEL_RANGE;
    } else if (value < -RC_DBUS_CHANNEL_RANGE) {
        value = -RC_DBUS_CHANNEL_RANGE;
    }
    if (value > RC_DBUS_DEADBAND) {
        return (int16_t)(value - RC_DBUS_DEADBAND);
    }
    if (value < -RC_DBUS_DEADBAND) {
        return (int16_t)(value + RC_DBUS_DEADBAND);
    }
    return 0;
}

static uint8_t rc_dbus_decode_frame(const uint8_t frame[RC_DBUS_FRAME_LENGTH],
                                    int16_t channel[5], uint8_t switches[2])
{
    channel[0] = (int16_t)((frame[0] | ((uint16_t)frame[1] << 8)) & 0x07FFU);
    channel[1] = (int16_t)(((frame[1] >> 3) | ((uint16_t)frame[2] << 5)) & 0x07FFU);
    channel[2] = (int16_t)(((frame[2] >> 6) | ((uint16_t)frame[3] << 2) |
                            ((uint16_t)frame[4] << 10)) & 0x07FFU);
    channel[3] = (int16_t)(((frame[4] >> 1) | ((uint16_t)frame[5] << 7)) & 0x07FFU);
    channel[RC_DBUS_CH_WHEEL] = (int16_t)((frame[16] | ((uint16_t)frame[17] << 8)) & 0x07FFU);
    switches[0] = (frame[5] >> 4) & 0x03U;
    switches[1] = (frame[5] >> 6) & 0x03U;

    uint8_t valid = (switches[0] != 0U && switches[1] != 0U);
    for (uint8_t i = 0U; i < 5U; ++i) {
        channel[i] = (int16_t)(channel[i] - RC_DBUS_CHANNEL_CENTER);
        if (i < 4U && (channel[i] < -RC_DBUS_CHANNEL_VALID_LIM ||
                       channel[i] > RC_DBUS_CHANNEL_VALID_LIM)) {
            valid = 0U;
        }
    }
    return valid;
}

void rc_dbus_uart_rx_event_callback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance != UART5) {
        return;
    }
    HAL_UART_RxEventTypeTypeDef event = HAL_UARTEx_GetRxEventType(huart);
    uint8_t valid = (event == HAL_UART_RXEVENT_IDLE && size == RC_DBUS_FRAME_LENGTH &&
                     discard_until_idle == 0U && huart->ErrorCode == HAL_UART_ERROR_NONE);
    rc_dbus_state.last_rx_size = size;
    discard_until_idle = (event != HAL_UART_RXEVENT_IDLE);

    int16_t channel[5];
    uint8_t switches[2];
    if (valid != 0U && rc_dbus_decode_frame(rc_rx_buffer, channel, switches) != 0U) {
        for (uint8_t i = 0U; i < 5U; ++i) {
            rc_dbus_state.channel[i] = channel[i];
        }
        rc_dbus_state.switch_position[0] = switches[0];
        rc_dbus_state.switch_position[1] = switches[1];
        rc_dbus_state.last_frame_ms = HAL_GetTick();
        rc_dbus_state.frame_count++;
        rc_dbus_state.online = 1U;
    } else {
        rc_dbus_state.invalid_frame_count++;
    }
    rc_dbus_start_receive();
}

void rc_dbus_uart_error_callback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART5) {
        return;
    }
    rc_dbus_state.uart_error_count++;
    rc_dbus_state.last_uart_error = huart->ErrorCode;
    discard_until_idle = 1U;
    if (HAL_UART_AbortReceive(huart) != HAL_OK) {
        rc_dbus_state.restart_error_count++;
    }
    rc_dbus_start_receive();
}
