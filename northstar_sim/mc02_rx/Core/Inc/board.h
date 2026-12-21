#ifndef NS_BOARD_H
#define NS_BOARD_H
#include "stm32h7xx_hal.h"
#include "measure.h"
extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef imu_spi, card_spi;
extern ADC_HandleTypeDef voltage_adc;
extern Diagnostics diag;
void board_setup(void);
int monitor_start(void);
void dbus_poll(NsObserver *o);
int elrs_uart_start(void);
void elrs_poll(void);
static inline uint32_t now_us(void) {return TIM2->CNT;}
void imu_init(void);
void imu_poll(void);
void sd_identify(void);
void voltage_poll(void);
#endif
