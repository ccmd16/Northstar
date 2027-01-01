#ifndef STM32_PLAY_WS2812_LED_H
#define STM32_PLAY_WS2812_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*主循环提交成功返回一，未提交返回零*/
int WS2812_Ctrl_Async(uint8_t r, uint8_t g, uint8_t b);

/*仅供关中断后的停机路径调用*/
void WS2812_Ctrl_FatalBlocking(uint8_t r, uint8_t g, uint8_t b);

static inline void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
    (void)WS2812_Ctrl_Async(r, g, b);
}

#ifdef __cplusplus
}
#endif

#endif
