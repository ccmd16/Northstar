#ifndef STM32_PLAY_VISION_COMM_H
#define STM32_PLAY_VISION_COMM_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_SOF              0xA5U
#define VISION_CMD_RX_MPC       0x02U
#define VISION_CMD_TX_STATE     0x82U
#define VISION_RX_PAYLOAD_LEN   29U
#define VISION_TX_PAYLOAD_LEN   23U
#define VISION_RX_FRAME_SIZE    (VISION_RX_PAYLOAD_LEN + 6U)
#define VISION_TX_FRAME_SIZE    (VISION_TX_PAYLOAD_LEN + 6U)
#define VISION_TX_PERIOD_MS     2U
#define VISION_TIMEOUT_MS       100U

#define VISION_YAW_VEL_MAX      8.0f
#define VISION_PITCH_VEL_MAX    4.0f
#define VISION_YAW_ACCEL_MAX    50.0f
#define VISION_PITCH_ACCEL_MAX  100.0f

#define VISION_ST_YAW_VALID     0x01U
#define VISION_ST_PITCH_VALID   0x02U
#define VISION_ST_READY         0x04U
#define VISION_ST_ONLINE        0x08U
#define VISION_ST_TRACKING      0x10U
#define VISION_ST_ACTIVE        0x20U
#define VISION_ST_FF_LIMITED    0x40U

typedef struct {
    /*协议俯仰低头为正，内部俯仰角和两阶前馈抬头为正*/
    float    target_yaw_rad;
    float    target_pitch_proto_rad;
    float    target_pitch_up_rad;
    float    yaw_vel_ff_rads;
    float    pitch_vel_ff_rads;
    float    yaw_accel_ff_rad_s2;
    float    pitch_accel_ff_rad_s2;
    float    distance_m;

    uint8_t  tracking;
    uint8_t  online;
    uint8_t  ready;
    uint8_t  active_tracking;
    uint8_t  ff_limited;
    uint8_t  last_rx_seq;
    uint8_t  crc_selftest_ok;         /* 1="123456789" -> 0x29B1 自检通过 */

    uint32_t last_rx_ms;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t rx_overflow_bytes;
    uint16_t rx_crc_errors;
    uint16_t rx_bad_frames;
} vision_state_t;

extern volatile vision_state_t g_vision_state;

uint16_t Vision_Crc16CcittFalse(const uint8_t *data, size_t len);
void     Vision_Init(void);

/* 在 USB CDC_Receive_HS 中断中调用：无锁入队，不做浮点运算 */
void     Vision_OnUsbRxBytes(const uint8_t *buf, uint32_t len);

void     Vision_PollInputs(uint32_t now_ms, int gimbal_ready);
void     Vision_SendState(uint32_t now_ms,
                          float world_yaw_rad,
                          float world_yaw_rads,
                          float pitch_up_rad,
                          float pitch_up_rads,
                          uint8_t status_flags);

static inline int Vision_IsTrackingActive(void)
{
    return g_vision_state.active_tracking != 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_VISION_COMM_H */
