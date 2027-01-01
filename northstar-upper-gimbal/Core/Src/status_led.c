#include "status_led.h"

enum { SELF_TEST_MS = 400U, WATCHDOG_MS = 3000U };

static const uint16_t period_ms[] = {
    [STATUS_LED_SOLID]        = 0U,
    [STATUS_LED_BREATHE]      = 2400U,
    [STATUS_LED_SLOW_BLINK]   = 1000U,
    [STATUS_LED_FAST_BLINK]   = 250U,
    [STATUS_LED_STROBE]       = 160U,
    [STATUS_LED_DOUBLE_FLASH] = 1600U,
    [STATUS_LED_CODE_N]       = 1800U,
    [STATUS_LED_OVERLAY_N]    = 2000U,
    [STATUS_LED_BLIP]         = 2500U,
};

/*伽马校正后的千分比亮度*/
static const uint16_t gamma22[64] = {
     60,  60,  60,  61,  62,  64,  65,   67,
     70,  73,  76,  80,  84,  89,  94,  100,
    106, 113, 120, 127, 135, 144, 153,  162,
    172, 183, 194, 206, 218, 231, 244,  258,
    272, 287, 302, 318, 334, 351, 369,  387,
    406, 425, 445, 466, 487, 508, 531,  553,
    577, 601, 625, 651, 676, 703, 730,  757,
    785, 814, 844, 874, 904, 936, 967, 1000
};

void StatusLed_Init(status_led_t *led, uint32_t now_ms, uint8_t wdg_reset)
{
    *led = (status_led_t){
        .phase_ms = now_ms,
        .startup_ms = wdg_reset ? WATCHDOG_MS : SELF_TEST_MS
    };
}

uint32_t StatusLed_Update(status_led_t *led, uint32_t now_ms, const status_led_effect_t *effect)
{
    uint32_t t = now_ms - led->phase_ms;
    uint32_t level = 1000U;
    uint32_t color;
    if (t < led->startup_ms)
    {
        if (led->startup_ms == WATCHDOG_MS)
        {
            color = (t / 80U) % 2U == 0U ? STATUS_LED_RED : STATUS_LED_MAGENTA;
        }
        else
        {
            color = STATUS_LED_WHITE;
            level = (t < SELF_TEST_MS / 2U ? t : SELF_TEST_MS - t) * 2000U / SELF_TEST_MS;
        }
    }
    else
    {
        if (led->startup_ms != 0U || effect->pattern != led->current.pattern ||
            effect->primary != led->current.primary || effect->secondary != led->current.secondary ||
            effect->flashes != led->current.flashes)
        {
            led->startup_ms = 0U;
            led->current = *effect;
            led->phase_ms = now_ms;
            t = 0U;
        }
        if ((unsigned)effect->pattern >= sizeof(period_ms) / sizeof(period_ms[0]))
        {
            return 0U;
        }
        const uint32_t period = period_ms[effect->pattern];
        if (period != 0U && t >= period)
        {
            t %= period;
            led->phase_ms = now_ms - t;
        }
        color = effect->primary;
        switch (effect->pattern)
        {
        case STATUS_LED_SOLID:
            break;
        case STATUS_LED_BREATHE:
            t = t / 25U * 25U;
            if (t > period / 2U)
            {
                t = period - t;
            }
            level = gamma22[(t * 63U + period / 4U) / (period / 2U)];
            break;
        case STATUS_LED_SLOW_BLINK:
        case STATUS_LED_FAST_BLINK:
        case STATUS_LED_STROBE:
            color = t < period / 2U ? effect->primary : effect->secondary;
            break;
        case STATUS_LED_DOUBLE_FLASH:
            color = t < 120U || (t >= 240U && t < 360U) ? effect->primary : 0U;
            break;
        case STATUS_LED_CODE_N:
        case STATUS_LED_OVERLAY_N:
        {
            if (effect->flashes < 1U || effect->flashes > 4U)
            {
                return 0U;
            }
            if (effect->pattern == STATUS_LED_CODE_N)
            {
                color = t < effect->flashes * 280U && t % 280U < 140U ? effect->primary : 0U;
                break;
            }
            /*四闪提前六十毫秒，保留完整的末次暗隔*/
            const uint32_t start = effect->flashes == 4U ? 1040U : 1100U;
            if (t >= start)
            {
                t -= start;
                color = t < effect->flashes * 240U && t % 240U < 120U ? effect->secondary : 0U;
            }
            else if (t >= start - 150U)
            {
                color = 0U;
            }
            break;
        }
        case STATUS_LED_BLIP:
            color = t < period - 150U ? effect->primary : effect->secondary;
            break;
        }
    }

    const uint32_t gain = level * STATUS_LED_BRIGHTNESS_PCT;
    if (gain == 100000U)
    {
        return color & 0xFFFFFFU;
    }
    uint32_t rgb = 0U;
    for (unsigned shift = 0U; shift < 24U; shift += 8U)
    {
        uint32_t channel = (color >> shift) & 0xFFU;
        rgb |= ((channel * gain + 50000U) / 100000U) << shift;
    }
    return rgb;
}
