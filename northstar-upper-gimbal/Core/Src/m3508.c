#include "main.h"
#include <stdlib.h>

enum { WAIT_FEEDBACK, PRIME, RAMP, RUN, FAULT };
enum { NO_FAULT, STALL, SPEED_FAULT, BUS_FAULT, HOT, CONFLICT, TX_FAULT, FEEDBACK_LOST };
enum { TARGET_RPM = (10 * 3591 + 187 / 2) / 187, CURRENT_LIMIT = 1200 };

volatile struct {
    uint32_t state, fault, feedback_count, drive_acks, zero_acks, running_ms;
    int32_t rpm, feedback_current, command;
    uint32_t angle, temperature, encoder_counts, last_rx_ms, feedback_current_peak;
} m3508_status;

void M3508_Update(FDCAN_HandleTypeDef *can)
{
    static uint32_t ready_since, start, last_control, last_motion, last_ack;
    static uint32_t prime_acks;
    static int32_t integral, previous_angle = -1, previous_command;
    static uint8_t pending;
    const FDCAN_TxHeaderTypeDef tx = {
        .Identifier = 0x200, .IdType = FDCAN_STANDARD_ID, .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8, .FDFormat = FDCAN_CLASSIC_CAN
    };
    uint32_t now = HAL_GetTick();
    int was_fault = m3508_status.state == FAULT;
    for (unsigned n = 0; n < 16 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            m3508_status.fault = BUS_FAULT;
            break;
        }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME ||
            rx.FDFormat != FDCAN_CLASSIC_CAN || rx.DataLength != FDCAN_DLC_BYTES_8) {
            continue;
        }
        if (rx.Identifier == 0x200) {
            m3508_status.fault = CONFLICT;
            continue;
        }
        int32_t angle = (data[0] << 8) | data[1];
        if (rx.Identifier != 0x201 || angle >= 8192) { continue; }
        if (!m3508_status.feedback_count || now - m3508_status.last_rx_ms > 30) {
            ready_since = now;
            previous_angle = -1;
        }
        m3508_status.rpm = (int16_t)((data[2] << 8) | data[3]);
        m3508_status.feedback_current = (int16_t)((data[4] << 8) | data[5]);
        uint32_t actual = (uint32_t)abs(m3508_status.feedback_current);
        if (actual > m3508_status.feedback_current_peak) { m3508_status.feedback_current_peak = actual; }
        m3508_status.temperature = data[6];
        m3508_status.angle = (uint32_t)angle;
        if (previous_angle >= 0) {
            int32_t delta = angle - previous_angle;
            if (delta > 4096) { delta -= 8192; }
            if (delta < -4096) { delta += 8192; }
            m3508_status.encoder_counts += (uint32_t)delta;
        }
        previous_angle = angle;
        m3508_status.last_rx_ms = now;
        ++m3508_status.feedback_count;
        if (m3508_status.temperature >= 65) { m3508_status.fault = HOT; }
        if (m3508_status.state == RAMP || m3508_status.state == RUN) {
            if (m3508_status.rpm > 400 || m3508_status.rpm < -80) { m3508_status.fault = SPEED_FAULT; }
        } else if (abs(m3508_status.rpm) > 5) {
            ready_since = now;
        }
    }

    if (pending && !(can->Instance->TXBRP & FDCAN_TX_BUFFER0)) {
        if (can->Instance->TXBTO & FDCAN_TX_BUFFER0) {
            if (previous_command) { ++m3508_status.drive_acks; }
            else { ++m3508_status.zero_acks; }
            last_ack = now;
        } else if (!m3508_status.fault) {
            m3508_status.fault = TX_FAULT;
        }
        pending = 0;
    }
    if (can->Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) { m3508_status.fault = BUS_FAULT; }
    if (!m3508_status.fault && pending && now - last_ack > 30) { m3508_status.fault = TX_FAULT; }
    if (now - m3508_status.last_rx_ms > 30 && m3508_status.state != WAIT_FEEDBACK &&
        m3508_status.state != FAULT) { m3508_status.fault = FEEDBACK_LOST; }
    if (m3508_status.fault) { m3508_status.state = FAULT; }
    if (m3508_status.state == WAIT_FEEDBACK && m3508_status.feedback_count >= 30 &&
        now - m3508_status.last_rx_ms <= 30 && now - ready_since >= 1200) {
        m3508_status.state = PRIME;
        prime_acks = m3508_status.zero_acks;
        start = now;
    }
    if (m3508_status.state == PRIME && now - start >= 500 &&
        m3508_status.zero_acks - prime_acks >= 50 && abs(m3508_status.rpm) <= 5) {
        m3508_status.state = RAMP;
        start = last_motion = now;
        integral = 0;
    }
    if (m3508_status.state == RAMP || m3508_status.state == RUN) {
        m3508_status.running_ms = now - start;
        if (m3508_status.state == RAMP && m3508_status.running_ms >= 1000) { m3508_status.state = RUN; }
        if (m3508_status.rpm >= TARGET_RPM / 4) { last_motion = now; }
        if (now - last_motion >= 3000) {
            m3508_status.state = FAULT;
            m3508_status.fault = STALL;
        }
    }

    if (!was_fault && m3508_status.state == FAULT) {
        m3508_status.command = 0;
        if (pending) {
            HAL_FDCAN_AbortTxRequest(can, FDCAN_TX_BUFFER0);
            pending = 0;
        }
    }
    uint32_t dt = now - last_control;
    if (dt < 5 || pending || (can->Instance->TXBRP & FDCAN_TX_BUFFER0)) { return; }
    last_control = now;
    int32_t command = 0;
    if (m3508_status.state == RAMP || m3508_status.state == RUN) {
        int32_t target = m3508_status.state == RAMP ? TARGET_RPM * (int32_t)m3508_status.running_ms / 1000 : TARGET_RPM;
        int32_t error = target - m3508_status.rpm;
        integral += 6 * error * (int32_t)(dt > 20 ? 20 : dt);
        if (integral > CURRENT_LIMIT * 1000) { integral = CURRENT_LIMIT * 1000; }
        if (integral < -CURRENT_LIMIT * 1000) { integral = -CURRENT_LIMIT * 1000; }
        command = 4 * error + integral / 1000;
        if (command > CURRENT_LIMIT) { command = CURRENT_LIMIT; }
        if (command < -CURRENT_LIMIT) { command = -CURRENT_LIMIT; }
    }
    m3508_status.command = command;
    if (m3508_status.state == WAIT_FEEDBACK || m3508_status.fault == CONFLICT) { return; }
    /*一号使用前两字节，其余三个电流槽保持零*/
    uint8_t payload[8] = {(uint8_t)((uint16_t)command >> 8), (uint8_t)command};
    if (HAL_FDCAN_AddMessageToTxBuffer(can, &tx, payload, FDCAN_TX_BUFFER0) != HAL_OK ||
        HAL_FDCAN_EnableTxBufferRequest(can, FDCAN_TX_BUFFER0) != HAL_OK) {
        if (!m3508_status.fault) { m3508_status.fault = TX_FAULT; }
    } else {
        if (!last_ack) { last_ack = now; }
        pending = 1;
        previous_command = command;
    }
}
