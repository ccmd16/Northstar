#include "ws2812_led.h"
#include "stm32h7xx_hal.h"

extern SPI_HandleTypeDef hspi6;

enum { RESET_BYTES = 100U };
static uint8_t txbuf[24U + RESET_BYTES];

static void encode_channel(uint8_t *dst, uint8_t value)
{
    for (unsigned i = 0; i < 8U; ++i)
    {
        dst[i] = (value & (0x80U >> i)) ? 0x78U : 0x60U;
    }
}

int WS2812_Ctrl_Async(uint8_t r, uint8_t g, uint8_t b)
{
    if (hspi6.State != HAL_SPI_STATE_READY || hspi6.Instance != SPI6 ||
        __HAL_RCC_SPI6_IS_CLK_DISABLED())
    {
        return 0;
    }

    encode_channel(txbuf, g);
    encode_channel(txbuf + 8, r);
    encode_channel(txbuf + 16, b);
    return HAL_SPI_Transmit_IT(&hspi6, txbuf, sizeof(txbuf)) == HAL_OK;
}

void WS2812_Ctrl_FatalBlocking(uint8_t r, uint8_t g, uint8_t b)
{
    if (hspi6.Instance != SPI6 || __HAL_RCC_SPI6_IS_CLK_DISABLED() ||
        (hspi6.State != HAL_SPI_STATE_READY && hspi6.State != HAL_SPI_STATE_BUSY_TX))
    {
        return;
    }

    uint32_t budget = 100000U;
    SPI6->IER = 0U;
    if ((SPI6->CR1 & SPI_CR1_CSTART) != 0U)
    {
        SPI6->CR1 |= SPI_CR1_CSUSP;
        while ((SPI6->CR1 & SPI_CR1_CSTART) != 0U && budget != 0U)
        {
            --budget;
        }
    }
    SPI6->CR1 &= ~SPI_CR1_SPE;
    if (budget == 0U)
    {
        return;
    }

    encode_channel(txbuf, g);
    encode_channel(txbuf + 8, r);
    encode_channel(txbuf + 16, b);

    /*先发送低电平隔开被中断的旧帧*/
    const uint32_t size = RESET_BYTES + sizeof(txbuf);
    SPI6->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_SUSPC | SPI_IFCR_UDRC;
    SPI6->CR2 = size;
    SPI6->CR1 |= SPI_CR1_SPE;
    SPI6->CR1 |= SPI_CR1_CSTART;
    for (uint32_t i = 0U; i < size && budget != 0U; --budget)
    {
        if ((SPI6->SR & SPI_SR_TXP) != 0U)
        {
            *(volatile uint8_t *)&SPI6->TXDR = i < RESET_BYTES ? 0U : txbuf[i - RESET_BYTES];
            ++i;
        }
    }
    while ((SPI6->SR & SPI_SR_EOT) == 0U && budget != 0U)
    {
        --budget;
    }
    SPI6->CR1 &= ~SPI_CR1_SPE;
    SPI6->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
}
