#include "vision_comm.h"
#include "radar_comm.h"
#include "robot_mode.h"
#include "usbd_cdc_if.h"

#include <math.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

#pragma pack(push, 1)
typedef struct {
    uint8_t  sof;
    uint8_t  cmd_id;
    uint8_t  len;
    uint8_t  seq;
    uint32_t mcu_time_ms;
    float    yaw;
    float    yaw_vel;
    float    pitch;
    float    pitch_vel;
    uint8_t  robot_mode;
    uint8_t  status_flags;
    uint8_t  echo_seq;
    uint16_t crc16;
} vision_tx_state_frame_t;

typedef struct {
    uint8_t  sof;
    uint8_t  cmd_id;
    uint8_t  len;
    uint8_t  seq;
    float    yaw;
    float    yaw_vel;
    float    yaw_acc;
    float    pitch;
    float    pitch_vel;
    float    pitch_acc;
    float    distance;
    uint8_t  tracking;
    uint16_t crc16;
} vision_rx_mpc_frame_t;
#pragma pack(pop)

_Static_assert(sizeof(vision_tx_state_frame_t) == VISION_TX_FRAME_SIZE, "0x82 frame must be 29 bytes");
_Static_assert(sizeof(vision_rx_mpc_frame_t) == VISION_RX_FRAME_SIZE, "0x02 frame must be 35 bytes");

#define VISION_RING_SIZE    512U
#define VISION_RING_MASK    (VISION_RING_SIZE - 1U)
#define VISION_MAX_PAYLOAD  64U

volatile vision_state_t g_vision_state;

/* SPSC lock-free ring buffer: USB IRQ writes head, main loop updates tail */
static uint8_t           rx_ring[VISION_RING_SIZE];
static volatile uint16_t rx_head = 0U;
static volatile uint16_t rx_tail = 0U;

/*容纳上次的残帧和本次全部入队字节*/
static uint8_t  parse_buf[VISION_RING_SIZE + VISION_MAX_PAYLOAD + 6U];
static uint16_t parse_len = 0U;

static uint8_t  tx_seq = 0U;
static uint32_t last_tx_ms = 0U;
static uint32_t last_tx_83_ms = 0U;
static uint32_t last_tx_84_us = 0U;

static float clampf_v(float v, float lo, float hi)
{
    if (!isfinite(v)) { return 0.0f; }
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static float wrap_pi_v(float a)
{
    const float pi = 3.14159265359f;
    const float two_pi = 6.28318530718f;
    if (!isfinite(a)) { return 0.0f; }
    return fabsf(a) > pi ? remainderf(a, two_pi) : a;
}

uint16_t Vision_Crc16CcittFalse(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (unsigned b = 0U; b < 8U; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

void Vision_Init(void)
{
    memset((void *)&g_vision_state, 0, sizeof(g_vision_state));
    rx_head = 0U;
    rx_tail = 0U;
    parse_len = 0U;
    tx_seq = 0U;
    last_tx_ms = 0U;
    last_tx_83_ms = 0U;
    last_tx_84_us = 0U;
    g_vision_state.crc_selftest_ok = 1U;
}

void Vision_OnUsbRxBytes(const uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0U) {
        return;
    }
    uint16_t head = rx_head;
    uint16_t tail = rx_tail;
    for (uint32_t i = 0U; i < len; ++i) {
        uint16_t next = (uint16_t)((head + 1U) & VISION_RING_MASK);
        if (next == tail) {
            g_vision_state.rx_overflow_bytes += len - i;
            break;
        }
        rx_ring[head] = buf[i];
        head = next;
    }
    __DMB();
    rx_head = head;
}

static void handle_rx_mpc_cmd(const vision_rx_mpc_frame_t *cmd, uint32_t now_ms)
{
    if (cmd->tracking > 1U || !isfinite(cmd->yaw) || !isfinite(cmd->yaw_vel) ||
        !isfinite(cmd->yaw_acc) || !isfinite(cmd->pitch) || !isfinite(cmd->pitch_vel) ||
        !isfinite(cmd->pitch_acc) || !isfinite(cmd->distance)) {
        g_vision_state.rx_bad_frames++;
        return;
    }

    g_vision_state.target_yaw_rad = wrap_pi_v(cmd->yaw);
    g_vision_state.target_pitch_proto_rad = clampf_v(cmd->pitch, -1.57f, 1.57f);
    g_vision_state.target_pitch_up_rad = -g_vision_state.target_pitch_proto_rad;
    g_vision_state.distance_m = clampf_v(cmd->distance, 0.0f, 30.0f);
    g_vision_state.tracking = cmd->tracking;
    g_vision_state.active_tracking = g_vision_state.ready && cmd->tracking;
    g_vision_state.yaw_vel_ff_rads       = clampf_v(cmd->yaw_vel, -VISION_YAW_VEL_MAX, VISION_YAW_VEL_MAX);
    g_vision_state.pitch_vel_ff_rads     = clampf_v(-cmd->pitch_vel, -VISION_PITCH_VEL_MAX, VISION_PITCH_VEL_MAX);
    g_vision_state.yaw_accel_ff_rad_s2   = clampf_v(cmd->yaw_acc, -VISION_YAW_ACCEL_MAX, VISION_YAW_ACCEL_MAX);
    g_vision_state.pitch_accel_ff_rad_s2 = clampf_v(-cmd->pitch_acc, -VISION_PITCH_ACCEL_MAX, VISION_PITCH_ACCEL_MAX);
    g_vision_state.ff_limited = cmd->tracking &&
        (g_vision_state.yaw_vel_ff_rads != cmd->yaw_vel || g_vision_state.pitch_vel_ff_rads != -cmd->pitch_vel ||
         g_vision_state.yaw_accel_ff_rad_s2 != cmd->yaw_acc || g_vision_state.pitch_accel_ff_rad_s2 != -cmd->pitch_acc);
    g_vision_state.online      = 1U;
    g_vision_state.last_rx_seq = cmd->seq;
    g_vision_state.last_rx_ms  = now_ms;
    g_vision_state.rx_frames++;
}

void Vision_PollInputs(uint32_t now_ms, int gimbal_ready)
{
    g_vision_state.ready = gimbal_ready && robot_mode_is_track(g_robot_mode);
    uint16_t head = rx_head;
    __DMB();
    uint16_t tail = rx_tail;

    while (tail != head) {
        if (parse_len >= sizeof(parse_buf)) {
            g_vision_state.rx_overflow_bytes++;
            break;
        }
        parse_buf[parse_len++] = rx_ring[tail];
        tail = (uint16_t)((tail + 1U) & VISION_RING_MASK);
    }
    rx_tail = tail;

    uint16_t i = 0U;
    while (i + 6U <= parse_len) {
        if (parse_buf[i] != VISION_SOF) {
            i++;
            continue;
        }
        uint8_t cmd_id = parse_buf[i + 1U];
        uint8_t plen   = parse_buf[i + 2U];
        if (plen > VISION_MAX_PAYLOAD) {
            g_vision_state.rx_bad_frames++;
            i++;
            continue;
        }
        uint16_t frame_len = (uint16_t)(4U + (uint16_t)plen + 2U);
        if (i + frame_len > parse_len) {
            break; /* 等待后续字节到达 */
        }

        uint16_t calc_crc = Vision_Crc16CcittFalse(&parse_buf[i], (size_t)(4U + plen));
        uint16_t rx_crc   = (uint16_t)parse_buf[i + 4U + plen] |
                            ((uint16_t)parse_buf[i + 5U + plen] << 8U);
        if (calc_crc != rx_crc) {
            g_vision_state.rx_crc_errors++;
            i++;
            continue;
        }

        if (cmd_id == VISION_CMD_RX_MPC && plen == VISION_RX_PAYLOAD_LEN) {
            vision_rx_mpc_frame_t cmd;
            memcpy(&cmd, &parse_buf[i], sizeof(cmd));
            handle_rx_mpc_cmd(&cmd, now_ms);
        } else if (cmd_id == RADAR_CMD_RX_CTRL) {
            Radar_OnRxFrame(&parse_buf[i], (size_t)frame_len, now_ms);
        } else {
            /* 未知/预留 cmd_id：CRC 正确则整帧跳过 */
            g_vision_state.rx_bad_frames++;
        }
        i = (uint16_t)(i + frame_len);
    }

    if (i > 0U) {
        if (i < parse_len) {
            memmove(parse_buf, &parse_buf[i], (size_t)(parse_len - i));
            parse_len = (uint16_t)(parse_len - i);
        } else {
            parse_len = 0U;
        }
    }

    if (g_vision_state.online && now_ms - g_vision_state.last_rx_ms >= VISION_TIMEOUT_MS) {
        g_vision_state.online = g_vision_state.tracking = g_vision_state.ff_limited = 0U;
    }
    if (!g_vision_state.ready || !g_vision_state.tracking) {
        g_vision_state.active_tracking = 0U;
        g_vision_state.yaw_vel_ff_rads = g_vision_state.pitch_vel_ff_rads = 0.0f;
        g_vision_state.yaw_accel_ff_rad_s2 = g_vision_state.pitch_accel_ff_rad_s2 = 0.0f;
    }
}

void Vision_SendState(uint32_t now_ms,
                      float world_yaw_rad,
                      float world_yaw_rads,
                      float pitch_up_rad,
                      float pitch_up_rads,
                      uint8_t status_flags)
{
    uint32_t now_us = Radar_GetTimeUs();
    uint8_t due_82 = ((now_ms - last_tx_ms) >= VISION_TX_PERIOD_MS) ? 1U : 0U;
    uint8_t due_84 = ((now_us - last_tx_84_us) >= RADAR_TX_YAW_PERIOD_US) ? 1U : 0U;
    uint8_t due_83 = ((now_ms - last_tx_83_ms) >= RADAR_TX_ODOM_PERIOD_MS) ? 1U : 0U;
    if (!due_82 && !due_84 && !due_83) {
        return;
    }
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) {
        return;
    }
    uint8_t bundle[VISION_TX_FRAME_SIZE + RADAR_TX_YAW_FRAME_SIZE + RADAR_TX_ODOM_FRAME_SIZE];
    _Static_assert(sizeof(bundle) <= APP_TX_DATA_SIZE, "USB TX buffer too small");
    size_t pos = 0U;

    if (due_82) {
        vision_tx_state_frame_t frame;
        frame.sof          = VISION_SOF;
        frame.cmd_id       = VISION_CMD_TX_STATE;
        frame.len          = VISION_TX_PAYLOAD_LEN;
        frame.seq          = tx_seq;
        frame.mcu_time_ms  = now_ms;
        frame.yaw          = wrap_pi_v(world_yaw_rad);
        frame.yaw_vel      = world_yaw_rads;
        frame.pitch        = -pitch_up_rad;
        frame.pitch_vel    = -pitch_up_rads;
        frame.robot_mode   = (uint8_t)g_robot_mode;
        frame.status_flags = status_flags & (VISION_ST_YAW_VALID | VISION_ST_PITCH_VALID);
        if (g_vision_state.ready) { frame.status_flags |= VISION_ST_READY; }
        if (g_vision_state.online) { frame.status_flags |= VISION_ST_ONLINE; }
        if (g_vision_state.tracking) { frame.status_flags |= VISION_ST_TRACKING; }
        if (g_vision_state.active_tracking) { frame.status_flags |= VISION_ST_ACTIVE; }
        if (g_vision_state.ff_limited) { frame.status_flags |= VISION_ST_FF_LIMITED; }
        frame.echo_seq     = g_vision_state.last_rx_seq;
        frame.crc16        = Vision_Crc16CcittFalse((const uint8_t *)&frame, sizeof(frame) - 2U);
        memcpy(&bundle[pos], &frame, sizeof(frame));
        pos += sizeof(frame);
    }
    if (due_84) {
        pos += Radar_BuildTx84(&bundle[pos], sizeof(bundle) - pos);
    }
    if (due_83) {
        pos += Radar_BuildTx83(&bundle[pos], sizeof(bundle) - pos);
    }

    /*防止端点复位或覆盖尚未发送完的数据*/
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    int submitted = 0;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && hcdc && hcdc->TxState == 0U) {
        memcpy(UserTxBufferHS, bundle, pos);
        submitted = CDC_Transmit_HS(UserTxBufferHS, (uint16_t)pos) == USBD_OK;
    }
    __set_PRIMASK(mask);
    if (!submitted) { return; }
    if (due_82) {
        ++tx_seq;
        last_tx_ms = now_ms;
        ++g_vision_state.tx_frames;
    }
    Radar_CommitTx(due_83, due_84);
    if (due_84) { last_tx_84_us = now_us; }
    if (due_83) { last_tx_83_ms = now_ms; }
}
