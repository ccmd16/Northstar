/* Host fixtures only, never include this directory in a board build. */
#ifndef NS_TEST_STM32H7XX_HAL_H
#define NS_TEST_STM32H7XX_HAL_H
#include <stdint.h>
typedef struct { uint32_t CCCR; } FDCAN_GlobalTypeDef;
typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    struct { uint32_t Mode, FrameFormat, RxFifo0ElmtsNbr, RxFifo1ElmtsNbr; } Init;
    int state;
} FDCAN_HandleTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, FDFormat, DataLength; } FDCAN_RxHeaderTypeDef;
enum { HAL_OK=0, HAL_ERROR=1, HAL_FDCAN_STATE_BUSY=2, FDCAN_RX_FIFO0=64, FDCAN_RX_FIFO1=65,
       FDCAN_MODE_BUS_MONITORING=2, FDCAN_FRAME_CLASSIC=0, FDCAN_STANDARD_ID=0,
       FDCAN_DATA_FRAME=0, FDCAN_CLASSIC_CAN=0, FDCAN_CCCR_MON=32, FDCAN_CCCR_INIT=1,
       FDCAN_CCCR_FDOE=256 };
#define FDCAN_DLC_BYTES_0 (0u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_1 (1u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_2 (2u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_3 (3u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_4 (4u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_5 (5u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_6 (6u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_7 (7u << NS_MOCK_SHIFT)
#define FDCAN_DLC_BYTES_8 (8u << NS_MOCK_SHIFT)
int HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *h);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo);
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data);
#endif
