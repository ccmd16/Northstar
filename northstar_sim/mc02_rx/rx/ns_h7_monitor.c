#include "ns_h7_monitor.h"
#include <string.h>

/* HAL releases have used different encodings for DataLength. Match the
 * vendor constants, never assume a raw nibble or shift value. */
static int classic_length(uint32_t dlc) {
    static const uint32_t lengths[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };
    for (int n = 0; n <= 8; ++n) if (lengths[n] == dlc) return n;
    return -1;
}

NsH7Result ns_h7_monitor_one(NsObserver *obs, const NsMap *map,
        FDCAN_HandleTypeDef *h, uint8_t bus, uint32_t fifo, uint32_t now_us) {
    if (!obs || !h || !h->Instance || !bus ||
        (fifo != FDCAN_RX_FIFO0 && fifo != FDCAN_RX_FIFO1) ||
        !(fifo == FDCAN_RX_FIFO0 ? h->Init.RxFifo0ElmtsNbr : h->Init.RxFifo1ElmtsNbr) ||
        h->Init.Mode != FDCAN_MODE_BUS_MONITORING ||
        h->Init.FrameFormat != FDCAN_FRAME_CLASSIC ||
        HAL_FDCAN_GetState(h) != HAL_FDCAN_STATE_BUSY) return NS_H7_CONFIG;
    /* Confirm actual peripheral, not just the CubeMX config in RAM. */
    if ((h->Instance->CCCR & (FDCAN_CCCR_MON | FDCAN_CCCR_FDOE | FDCAN_CCCR_INIT))
        != FDCAN_CCCR_MON) return NS_H7_CONFIG;
    if (!HAL_FDCAN_GetRxFifoFillLevel(h, fifo)) return NS_H7_EMPTY;
    FDCAN_RxHeaderTypeDef header = {0};
    uint8_t payload[64] = {0}; /* HAL copies data before the type is known. */
    if (HAL_FDCAN_GetRxMessage(h, fifo, &header, payload) != HAL_OK) return NS_H7_READ;
    const int length = classic_length(header.DataLength);
    if (header.IdType != FDCAN_STANDARD_ID || header.Identifier > 0x7ffu ||
        header.RxFrameType != FDCAN_DATA_FRAME || header.FDFormat != FDCAN_CLASSIC_CAN ||
        length < 0) {
        ++obs->invalid;
        return NS_H7_REJECTED;
    }
    NsFrame f = {.bus = bus, .id = (uint16_t)header.Identifier, .dlc = (uint8_t)length};
    memcpy(f.data, payload, f.dlc);
    int rc = ns_observe_frame(obs, map, &f, now_us);
    return rc < 0 ? NS_H7_REJECTED : (rc ? NS_H7_DECODED : NS_H7_OBSERVED);
}
