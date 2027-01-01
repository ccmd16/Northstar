#include "ff.h"
#include "diskio.h"
#include "sd_spi.h"

#include <stddef.h>

#define DEV_SD 0

static volatile DSTATUS sd_stat = STA_NOINIT;

DSTATUS disk_status(BYTE pdrv) {
    if (pdrv != DEV_SD) {
        return STA_NOINIT;
    }
    return sd_stat;
}

DSTATUS disk_initialize(BYTE pdrv) {
    if (pdrv != DEV_SD) {
        return STA_NOINIT;
    }

    if (SdSpiInit() == 0) {
        sd_stat &= (BYTE)~STA_NOINIT;
    } else {
        sd_stat = STA_NOINIT;
    }
    return sd_stat;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != DEV_SD || buff == NULL || count == 0U) {
        return RES_PARERR;
    }
    if ((sd_stat & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }

    return (SdSpiRead((uint8_t *)buff, (uint32_t)sector, (uint32_t)count) == 0) ? RES_OK : RES_ERROR;
}

#if FF_FS_READONLY == 0
DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count) {
    if (pdrv != DEV_SD || buff == NULL || count == 0U) {
        return RES_PARERR;
    }
    if ((sd_stat & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }

    return (SdSpiWrite((const uint8_t *)buff, (uint32_t)sector, (uint32_t)count) == 0) ? RES_OK : RES_ERROR;
}
#endif

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    if (pdrv != DEV_SD) {
        return RES_PARERR;
    }
    if ((sd_stat & STA_NOINIT) != 0U) {
        return RES_NOTRDY;
    }

    switch (cmd) {
    case CTRL_SYNC:
        return (SdSpiSync() == 0) ? RES_OK : RES_ERROR;

    case GET_SECTOR_COUNT: {
        uint32_t sectors = 0UL;
        if (buff == NULL) {
            return RES_PARERR;
        }
        if (SdSpiGetSectorCount(&sectors) != 0) {
            return RES_ERROR;
        }
        *(DWORD *)buff = (DWORD)sectors;
        return RES_OK;
    }

    case GET_SECTOR_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(WORD *)buff = 512U;
        return RES_OK;

    case GET_BLOCK_SIZE:
        if (buff == NULL) {
            return RES_PARERR;
        }
        *(DWORD *)buff = 1UL;
        return RES_OK;

    default:
        return RES_PARERR;
    }
}
