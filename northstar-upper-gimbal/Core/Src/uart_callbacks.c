#include "main.h"
#ifdef MC02_CHASSIS
#include "rc_dbus.h"
#endif
#include "ext_imu.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
#ifdef MC02_CHASSIS
    if (huart->Instance == UART5) {
        rc_dbus_uart_rx_event_callback(huart, size);
    }
#else
    (void)huart;
    (void)size;
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
#ifdef MC02_CHASSIS
    if (huart->Instance == UART5) {
        rc_dbus_uart_error_callback(huart);
    } else
#endif
    if (huart->Instance == USART1) {
        ext_imu_uart_error_callback(huart);
    }
}
