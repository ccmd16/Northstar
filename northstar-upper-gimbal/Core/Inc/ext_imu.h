#ifndef STM32_PLAY_EXT_IMU_H
#define STM32_PLAY_EXT_IMU_H

#include <stdint.h>
#include "main.h"

#define EXT_IMU_RATE_FILTER_MS  1.0f

enum {
    EXT_IMU_CFG_PENDING = 0U,
    EXT_IMU_CFG_OK_921600,
    EXT_IMU_CFG_NO_DATA = 3U,
    EXT_IMU_CFG_UART_ERROR = 4U,
    EXT_IMU_CFG_RATE_ERROR = 6U,
    EXT_IMU_CFG_MAG_AIDING = 7U
};

typedef struct {
    uint32_t online;
    uint32_t attitude_valid;
    uint32_t sample_count;
    uint32_t error_count;
    uint32_t rx_bytes;
    uint32_t last_sample_ms;
    uint32_t baud_rate;
    uint32_t config_status;
    uint32_t startup_rate_hz;
    /*保留传感器原始轴向供安装标定*/
    float accel_mps2[3], gyro_dps[3], quat[4];
    float raw_roll_deg, raw_pitch_deg, raw_yaw_deg;
    float lin_acc_mps2[3];
    /*云台坐标按前左上排列，偏航左转为正，俯仰抬头为正*/
    float gimbal_acc_g[3], gimbal_gyro_dps[3];
    float lin_acc_horiz[2];
    float roll_deg, pitch_up_deg, yaw_deg;
    float roll_rate_dps, pitch_rate_dps, yaw_rate_dps;
    float temperature_c;
    uint8_t raw_sample[32];
} ext_imu_state_t;

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern volatile ext_imu_state_t ext_imu_state;

void ext_imu_init(void);
void ext_imu_update(void);
void ext_imu_uart_error_callback(UART_HandleTypeDef *huart);

#endif
