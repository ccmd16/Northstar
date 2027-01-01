#ifndef NORTHSTAR_SD_SPI_H_
#define NORTHSTAR_SD_SPI_H_

#include <stdint.h>

typedef enum {
    SD_SPI_CARD_NONE = 0,
    SD_SPI_CARD_MMC,
    SD_SPI_CARD_SDSC,
    SD_SPI_CARD_SDHC
} SdSpiCardType;

int SdSpiInit(void);
int SdSpiLastErr(void);
int SdSpiIsReady(void);
SdSpiCardType SdSpiGetCardType(void);
int SdSpiRead(uint8_t *buf, uint32_t sector, uint32_t count);
int SdSpiWrite(const uint8_t *buf, uint32_t sector, uint32_t count);
int SdSpiGetSectorCount(uint32_t *out_sectors);
int SdSpiSync(void);

#endif /* NORTHSTAR_SD_SPI_H_ */
