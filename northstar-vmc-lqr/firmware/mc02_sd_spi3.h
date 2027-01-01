#ifndef NORTHSTAR_MC02_SD_SPI3_H_
#define NORTHSTAR_MC02_SD_SPI3_H_

#include <stdint.h>

typedef enum {
    SD_SPI_PORT_SPEED_INIT = 0,
    SD_SPI_PORT_SPEED_FAST
} SdSpiPortSpeed;

void SdSpiPortCsHigh(void);
void SdSpiPortCsLow(void);
uint8_t SdSpiPortTxrx(uint8_t data);
uint32_t SdSpiPortTickMs(void);
void SdSpiPortDelayMs(uint32_t ms);

int SdSpiPortTxrxDma(const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms);
int SdSpiPortReceive(uint8_t *buf, uint16_t len, uint32_t timeout_ms);
int SdSpiPortTransmit(const uint8_t *buf, uint16_t len, uint32_t timeout_ms);

void SdSpiPortSetSpeed(SdSpiPortSpeed speed);

#endif /* NORTHSTAR_MC02_SD_SPI3_H_ */
