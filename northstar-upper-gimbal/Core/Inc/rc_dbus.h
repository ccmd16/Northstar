#ifndef STM32_PLAY_RC_DBUS_H
#define STM32_PLAY_RC_DBUS_H

#include "main.h"

/* MC02 UART5 (PD2, AF8) DJI DBUS 18-byte protocol: 100000 bps, 8E2 (9B + Even + 2 stop) */
#define RC_DBUS_FRAME_LENGTH      18U
#define RC_DBUS_CHANNEL_CENTER    1024
#define RC_DBUS_CHANNEL_RANGE     660
#define RC_DBUS_CHANNEL_VALID_LIM 700
#define RC_DBUS_DEADBAND          10
#define RC_DBUS_STICK_SPAN        (RC_DBUS_CHANNEL_RANGE - RC_DBUS_DEADBAND)
#define RC_DBUS_TIMEOUT_MS        100U

/* 3-position switch codes */
#define RC_DBUS_SW_UP             1U
#define RC_DBUS_SW_DOWN           2U
#define RC_DBUS_SW_MID            3U

/* Channel & switch indices matching DJI DT7/DR16 DBUS
 *   switch_position[0]: 右拨杆 (GPS=UP=1, 中ATTI=MID=3, 下ATTI=DOWN=2)
 *   switch_position[1]: 左拨杆 (OFF=UP=1, CL=MID=3, HL=DOWN=2)
 */
#define RC_DBUS_SW_RIGHT_INDEX    0U
#define RC_DBUS_SW_LEFT_INDEX     1U
#define RC_DBUS_CH_YAW            0U  /* 右杆横向控制云台偏航 */
#define RC_DBUS_CH_PITCH          1U  /* 右杆纵向控制云台俯仰 */
#define RC_DBUS_CH_RIGHT          2U  /* 左杆横向: +右, -左 */
#define RC_DBUS_CH_FORWARD        3U  /* 左杆纵向: 沿云台朝向前进/后退 */
#define RC_DBUS_CH_WHEEL          4U  /* 左上滚轮 */

typedef struct {
    int16_t channel[5];
    uint8_t switch_position[2];
    uint8_t online;
    uint32_t last_frame_ms;
    uint32_t frame_count;
    uint32_t invalid_frame_count;
    uint32_t uart_error_count;
    uint32_t last_uart_error;
    uint32_t restart_error_count;
    uint16_t last_rx_size;
} rc_dbus_state_t;

extern UART_HandleTypeDef huart5;
extern volatile rc_dbus_state_t rc_dbus_state;

uint8_t rc_dbus_init(void);
void rc_dbus_sample(rc_dbus_state_t *out);
int16_t rc_dbus_apply_deadband(int16_t value);
void rc_dbus_uart_rx_event_callback(UART_HandleTypeDef *huart, uint16_t size);
void rc_dbus_uart_error_callback(UART_HandleTypeDef *huart);

#endif
