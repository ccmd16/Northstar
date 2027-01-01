#include "dm_motor.h"
#include "telemetry_details.h"

#include <math.h>
#include <string.h>

static float dm_clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

void DM_Motor_Init(dm_motor_t *m,
                   uint8_t esc_id,
                   uint32_t tx_buffer,
                   uint8_t bus_idx,
                   float pmax,
                   float vmax,
                   float tmax)
{
    memset(m, 0, sizeof(*m));
    m->esc_id        = esc_id;
    m->tx_buffer     = tx_buffer;
    m->bus_idx       = bus_idx;
    m->pmax          = pmax;
    m->vmax          = vmax;
    m->tmax          = tmax;
    m->checked       = DM_REG_COUNT; /* 使用各轴实测固化量程，不再上电逐项轮询 5 寄存器 */
    m->timeout_ticks = 1000U;
}

void DM_Motor_CheckTimeout(dm_motor_t *m, uint32_t now_ms, int bus_off)
{
    if (bus_off || (now_ms - m->status_ms) >= DM_FEEDBACK_MS) {
        m->angle_good  = 0U;
        m->status_seen = 0U;
        m->online      = 0U;
        m->ok          = 0U;
        if (m->phase == DM_PHASE_RUNNING) {
            m->phase = DM_PHASE_OFF;
        }
    }
}

int DM_Motor_OnRxFrame(dm_motor_t *m,
                       const uint8_t data[8],
                       uint32_t now_ms,
                       uint8_t *out_is_mit)
{
    if (out_is_mit) { *out_is_mit = 0U; }

    if ((data[0] & 0x0FU) != m->esc_id) {
        m->bad_frames++;
        return 0;
    }

    uint8_t st = data[0] >> 4U;
    m->motor_state = st;
    if (st != 1U) {
        m->disable_req = 0U;
    }

    uint16_t pos_raw = (uint16_t)(((uint16_t)data[1] << 8U) | data[2]);
    int speed_raw    = ((int)data[3] << 4) | (data[4] >> 4);
    int torque_raw   = ((data[4] & 0x0F) << 8) | data[5];

    m->pos_raw     = pos_raw;
    m->vel_raw     = (uint16_t)speed_raw;
    m->torque_raw  = (uint16_t)torque_raw;
    m->mos_temp    = data[6];
    m->coil_temp   = data[7];
    m->speed       = (speed_raw == 2047 || speed_raw == 2048) ? 0.0f :
        ((float)speed_raw * (2.0f * m->vmax / 4095.0f) - m->vmax);
    m->torque      = (float)torque_raw * (2.0f * m->tmax / 4095.0f) - m->tmax;
    m->status_ms   = now_ms;
    m->status_seen = 1U;
    m->ever_seen   = 1U;
    m->rx_frames++;
    m->angle_good  = DM_READY_FRAMES;
    m->online      = 1U;

    if (out_is_mit) { *out_is_mit = 1U; }
    return 1;
}

int DM_Motor_EvalState(dm_motor_t *m,
                       uint32_t now_ms,
                       int *out_just_enabled)
{
    if (out_just_enabled) { *out_just_enabled = 0; }

    m->online = (uint8_t)(m->status_seen && m->angle_good >= DM_READY_FRAMES);
    int ok = m->online && m->motor_state <= 1U && !m->disable_req;

    if (m->phase == DM_PHASE_ENABLING) {
        if (ok && m->motor_state == 1U) {
            m->phase        = DM_PHASE_RUNNING;
            m->enable_fails = 0U;
            m->control_ms   = now_ms;
            if (out_just_enabled) { *out_just_enabled = 1; }
        } else if (!m->online || m->motor_state > 1U || (now_ms - m->start_ms) >= DM_ENABLE_MS) {
            /* 使能超时或报错直接退回 OFF，由 IdleTx 自动清错/重使能，不罚站冷却 */
            m->phase = DM_PHASE_OFF;
            if (m->enable_fails < 255U) { m->enable_fails++; }
            ok = 0;
        }
    } else if (m->phase == DM_PHASE_RUNNING) {
        if (!ok || m->motor_state != 1U) {
            m->phase = DM_PHASE_OFF;
            ok = 0;
        }
    } else {
        /* 已处于使能态（如 MCU 热重启后电机仍上电运行）：直接无缝接管 */
        if (ok && m->motor_state == 1U) {
            m->phase        = DM_PHASE_RUNNING;
            m->enable_fails = 0U;
            m->control_ms   = now_ms;
            if (out_just_enabled) { *out_just_enabled = 1; }
        } else {
            ok = ok && (m->motor_state == 0U);
        }
    }

    m->ok = (uint8_t)ok;
    return ok;
}

void DM_Motor_RequestDisable(dm_motor_t *m, FDCAN_HandleTypeDef *can)
{
    m->phase       = DM_PHASE_OFF;
    m->disable_req = 1U;
    if (can->Instance->TXBRP & m->tx_buffer) {
        HAL_FDCAN_AbortTxRequest(can, m->tx_buffer);
    }
}

void DM_Motor_ServiceIdleTx(dm_motor_t *m,
                            FDCAN_HandleTypeDef *can,
                            uint32_t now_ms,
                            int bus_off,
                            int drive_enable)
{
    uint32_t tx_age = now_ms - m->tx_ms;
    int send_disable = (m->disable_req == 1U) ||
                       (m->disable_req && (now_ms - m->disable_ms) >= DM_STATUS_MS);

    if (bus_off || (!send_disable && tx_age < 1U)) {
        return;
    }
    if (can->Instance->TXBRP & m->tx_buffer) {
        if (tx_age >= DM_STATUS_MS) {
            HAL_FDCAN_AbortTxRequest(can, m->tx_buffer);
        }
        return;
    }

    FDCAN_TxHeaderTypeDef tx = {
        .Identifier  = 0x7FFU,
        .IdType      = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength  = FDCAN_DLC_BYTES_8,
        .FDFormat    = FDCAN_CLASSIC_CAN
    };
    uint8_t data[8] = {m->esc_id, 0U, 0xCCU, 0U, 0U, 0U, 0U, 0U};
    uint8_t action  = 0U;

    if (send_disable) {
        tx.Identifier = m->esc_id;
        memset(data, 0xFF, 7);
        data[7] = 0xFDU;
        action  = 0xFDU;
    } else if (drive_enable) {
        if (m->status_seen && m->motor_state > 1U) {
            /* 电机故障态（过压/欠压/超温等）：每 20 ms 自动发送 0xFB 清错自救 */
            if (tx_age >= DM_STATUS_MS) {
                tx.Identifier = m->esc_id;
                memset(data, 0xFF, 7);
                data[7] = 0xFBU;
                action  = 0xFBU;
            }
        } else if (m->phase == DM_PHASE_OFF || tx_age >= DM_STATUS_MS) {
            /* 失能或重使能：发送 0xFC 使能帧 */
            tx.Identifier = m->esc_id;
            memset(data, 0xFF, 7);
            data[7] = 0xFCU;
            action  = 0xFCU;
        }
    } else if (!m->status_seen ? (tx_age >= DM_STATUS_MS) : ((now_ms - m->status_ms) >= DM_STATUS_MS)) {
        action = 0xCCU;
    }

    if (action == 0U) {
        return;
    }

    m->tx_ms = now_ms;
    if (HAL_FDCAN_AddMessageToTxBuffer(can, &tx, data, m->tx_buffer) == HAL_OK &&
        HAL_FDCAN_EnableTxBufferRequest(can, m->tx_buffer) == HAL_OK) {
        ++g_v4_details.bus[m->bus_idx].tx_count;
        if (action == 0xFDU) {
            m->disable_req = 2U;
            m->disable_ms  = now_ms;
        } else if (action == 0xFCU && m->phase == DM_PHASE_OFF) {
            m->start_ms = now_ms;
            m->phase    = DM_PHASE_ENABLING;
            m->enables++;
        }
    } else {
        m->tx_errors++;
        ++g_v4_details.bus[m->bus_idx].tx_errors;
    }
}

int DM_Motor_SendMit(dm_motor_t *m,
                     FDCAN_HandleTypeDef *can,
                     uint32_t now_ms,
                     int bus_off,
                     float v_des,
                     float kd,
                     float t_cmd)
{
    if (bus_off) {
        return 0;
    }
    if (can->Instance->TXBRP & m->tx_buffer) {
        if ((now_ms - m->tx_ms) >= DM_STATUS_MS) {
            HAL_FDCAN_AbortTxRequest(can, m->tx_buffer);
        }
        return 0;
    }

    v_des = dm_clampf(v_des, -m->vmax, m->vmax);
    kd    = dm_clampf(kd, 0.0f, 5.0f);
    t_cmd = dm_clampf(t_cmd, -m->tmax, m->tmax);

    uint16_t vel_u    = (uint16_t)roundf((v_des + m->vmax) * (4095.0f / (2.0f * m->vmax)));
    uint16_t torque_u = (uint16_t)roundf((t_cmd + m->tmax) * (4095.0f / (2.0f * m->tmax)));
    uint16_t kd_u     = (uint16_t)roundf(kd * (4095.0f / 5.0f));

    FDCAN_TxHeaderTypeDef tx = {
        .Identifier  = m->esc_id,
        .IdType      = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength  = FDCAN_DLC_BYTES_8,
        .FDFormat    = FDCAN_CLASSIC_CAN
    };
    uint8_t data[8];
    data[0] = 0x80U;
    data[1] = 0x00U;
    data[2] = (uint8_t)(vel_u >> 4U);
    data[3] = (uint8_t)((vel_u & 0x0FU) << 4U);
    data[4] = 0x00U;
    data[5] = (uint8_t)(kd_u >> 4U);
    data[6] = (uint8_t)((kd_u << 4U) | (torque_u >> 8U));
    data[7] = (uint8_t)torque_u;

    m->tx_ms = now_ms;
    if (HAL_FDCAN_AddMessageToTxBuffer(can, &tx, data, m->tx_buffer) == HAL_OK &&
        HAL_FDCAN_EnableTxBufferRequest(can, m->tx_buffer) == HAL_OK) {
        ++g_v4_details.bus[m->bus_idx].tx_count;
        m->control_ms = now_ms;
        m->controls++;
        return 1;
    }

    m->tx_errors++;
    ++g_v4_details.bus[m->bus_idx].tx_errors;
    return 0;
}
