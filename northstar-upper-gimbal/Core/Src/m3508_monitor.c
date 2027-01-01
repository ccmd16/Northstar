#include "main.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

uint32_t c620_status_color = 0x000016U;
char c620_report[640];

static struct {
    uint32_t total, interval, last_ms;
    uint16_t angle;
    int16_t rpm, current;
    uint8_t temperature;
} motors[4];

void M3508_Update(FDCAN_HandleTypeDef *can)
{
    static uint32_t last_report, overflows, invalid, read_errors, bus_errors;
    uint32_t now = HAL_GetTick();
    for (unsigned n = 0; n < 16 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            ++read_errors;
            break;
        }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8 ||
            rx.Identifier < 0x201U || rx.Identifier > 0x204U || data[0] >= 32U) {
            ++invalid;
            continue;
        }
        unsigned i = rx.Identifier - 0x201U;
        motors[i].angle = (data[0] << 8) | data[1];
        motors[i].rpm = (int16_t)((data[2] << 8) | data[3]);
        motors[i].current = (int16_t)((data[4] << 8) | data[5]);
        motors[i].temperature = data[6];
        motors[i].last_ms = now;
        ++motors[i].total;
        ++motors[i].interval;
    }
    if (can->Instance->IR & FDCAN_IR_RF0L) {
        can->Instance->IR = FDCAN_IR_RF0L;
        ++overflows;
    }

    uint32_t elapsed = now - last_report;
    if (elapsed < 1000U) { return; }
    last_report = now;
    uint32_t psr = can->Instance->PSR;
    uint32_t ecr = can->Instance->ECR;
    bus_errors += (ecr & FDCAN_ECR_CEL) >> FDCAN_ECR_CEL_Pos;
    unsigned online = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (motors[i].total && now - motors[i].last_ms <= 50U) { ++online; }
    }
    c620_status_color = online == 4 ? 0x000F00U : (online ? 0x1C0A00U : 0x000016U);
    if (psr & (FDCAN_PSR_BO | FDCAN_PSR_EP | FDCAN_PSR_EW)) {
        c620_status_color = 0x1E0000U;
    }

    int len = snprintf(c620_report, sizeof(c620_report),
        "CAN1 1Mbps ACK=HW DATA_TX=OFF ms=%lu online=%u/4 bus=%s REC=%lu TEC=%lu "
        "errors=%lu overflow=%lu invalid=%lu read_err=%lu\r\n",
        (unsigned long)now, online, (psr & FDCAN_PSR_BO) ? "BUS_OFF" :
        (psr & FDCAN_PSR_EP) ? "PASSIVE" : (psr & FDCAN_PSR_EW) ? "WARNING" : "ACTIVE",
        (unsigned long)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos),
        (unsigned long)(ecr & FDCAN_ECR_TEC), (unsigned long)bus_errors,
        (unsigned long)overflows, (unsigned long)invalid, (unsigned long)read_errors);
    if (len < 0 || (size_t)len >= sizeof(c620_report)) { return; }
    for (unsigned i = 0; i < 4; ++i) {
        uint32_t age = now - motors[i].last_ms;
        unsigned hz = (motors[i].interval * 1000U + elapsed / 2U) / elapsed;
        motors[i].interval = 0;
        int n = snprintf(c620_report + len, sizeof(c620_report) - len,
            "0x%03X %s %uHz count=%lu age_ms=%ld angle=%u rpm=%d current_raw=%d temp_C=%u\r\n",
            0x201U + i, motors[i].total && age <= 50U ? "ONLINE" : "OFFLINE",
            hz, (unsigned long)motors[i].total, motors[i].total ? (long)age : -1L,
            (unsigned)motors[i].angle, motors[i].rpm, motors[i].current,
            (unsigned)motors[i].temperature);
        if (n < 0 || (size_t)n >= sizeof(c620_report) - len) { return; }
        len += n;
    }

    /*仅在端点空闲时复制，避免覆盖正在发送的数据*/
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState) {
        memcpy(UserTxBufferHS, c620_report, len);
        CDC_Transmit_HS(UserTxBufferHS, (uint16_t)len);
    }
    __set_PRIMASK(mask);
}
