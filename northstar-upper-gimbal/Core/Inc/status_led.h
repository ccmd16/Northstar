#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef STATUS_LED_BRIGHTNESS_PCT
#define STATUS_LED_BRIGHTNESS_PCT 100U
#endif
#if STATUS_LED_BRIGHTNESS_PCT < 0 || STATUS_LED_BRIGHTNESS_PCT > 100
#error "亮度百分比超出范围"
#endif

#define STATUS_LED_FATAL_RED  0x8C0000U
#define STATUS_LED_RED        0x6C0000U
#define STATUS_LED_ORANGE     0x741600U
#define STATUS_LED_AMBER      0x6C2400U
#define STATUS_LED_YELLOW     0x684400U
#define STATUS_LED_GREEN      0x005000U
#define STATUS_LED_CYAN       0x00485CU
#define STATUS_LED_BLUE       0x000070U
#define STATUS_LED_MAGENTA    0x600054U
#define STATUS_LED_WHITE      0x544448U
#define STATUS_LED_DIM_WHITE  0x342A2EU
#define STATUS_LED_ICE_BLUE   0x183860U

typedef enum
{
    STATUS_LED_SOLID,
    STATUS_LED_BREATHE,
    STATUS_LED_SLOW_BLINK,
    STATUS_LED_FAST_BLINK,
    STATUS_LED_STROBE,
    STATUS_LED_DOUBLE_FLASH,
    STATUS_LED_CODE_N,
    STATUS_LED_OVERLAY_N,
    STATUS_LED_BLIP
} status_led_pattern_t;

typedef struct
{
    status_led_pattern_t pattern;
    /*颜色按红绿蓝各八位排列，副色为零表示熄灭*/
    uint32_t primary;
    uint32_t secondary;
    /*编码闪和插播闪使用一至四次，越界时熄灭*/
    uint8_t flashes;
} status_led_effect_t;

typedef struct
{
    status_led_effect_t current;
    uint32_t phase_ms;
    uint16_t startup_ms;
} status_led_t;

/*初始化启动灯效，直接将实例清零可跳过启动灯效*/
void StatusLed_Init(status_led_t *led, uint32_t now_ms, uint8_t wdg_reset);

/*按毫秒时间戳计算颜色，灯效变化时重置相位*/
uint32_t StatusLed_Update(status_led_t *led, uint32_t now_ms, const status_led_effect_t *effect);

#ifdef __cplusplus
}
#endif

#endif
