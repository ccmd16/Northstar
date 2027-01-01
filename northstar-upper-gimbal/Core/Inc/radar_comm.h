#ifndef STM32_PLAY_RADAR_COMM_H
#define STM32_PLAY_RADAR_COMM_H

#include "robot_mode.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 谷底石 RoboMaster 雷达导航与双自转通信协议 (USB-C CDC，与自瞄共用 0xA5 + CRC-16/CCITT-FALSE)
 *   下行 0x03 (上位机 -> MCU): 26 B (len=20), 100 Hz, 控制与停车心跳帧
 *   上行 0x83 (MCU -> 上位机): 40 B (len=34), 100 Hz, 底盘状态与里程计帧
 *   上行 0x84 (MCU -> 上位机): 32 B (len=26), 250 Hz, 大 Yaw 与双自转高频反馈帧 (1 MHz us 时标)
 *   坐标系: ROS REP-103 (+X 前, +Y 左, +Z 逆时针左转为正, m/s, rad/s, rad)
 */
#define RADAR_CMD_RX_CTRL         0x03U
#define RADAR_CMD_TX_ODOM         0x83U
#define RADAR_CMD_TX_YAW_FB       0x84U

#define RADAR_RX_PAYLOAD_LEN      20U
#define RADAR_RX_FRAME_SIZE       (RADAR_RX_PAYLOAD_LEN + 6U)
#define RADAR_TX_ODOM_PAYLOAD_LEN 34U
#define RADAR_TX_ODOM_FRAME_SIZE  40U
#define RADAR_TX_YAW_PAYLOAD_LEN  26U
#define RADAR_TX_YAW_FRAME_SIZE   32U

#define RADAR_PROTO_VERSION       2U
#define RADAR_CAPS_FIXED          0x0FU  /* bit4 TRACKING_ARB = 0 */
#define RADAR_MAX_TTL_MS          200U
#define RADAR_TX_ODOM_PERIOD_MS   10U    /* 100 Hz */
#define RADAR_TX_YAW_PERIOD_US    4000U  /* 250 Hz */

/* 0x03 flags */
#define RADAR_FLAG_ENABLE         0x01U
#define RADAR_FLAG_INDEP_SPIN     0x02U

/* 0x03 / 0x84 mode */
enum {
    RADAR_MODE_STOP     = 0U,
    RADAR_MODE_HOLD     = 1U,
    RADAR_MODE_PATROL   = 2U,
    RADAR_MODE_TRACKING = 3U, /* 本车不支持，使能即拒收 */
};

/* 0x83 robot_mode 编码 */
enum {
    RADAR_RMODE_ESTOP        = 0U,
    RADAR_RMODE_MANUAL       = 1U,
    RADAR_RMODE_SPINTOP      = 2U,
    RADAR_RMODE_STANDBY      = 3U,
    RADAR_RMODE_VISION       = 4U,
    RADAR_RMODE_RADAR_NAV    = 5U,
};

/* 0x83 status_flags */
#define RADAR_ST_NAV_GEAR         0x01U
#define RADAR_ST_ACTIVE           0x02U
#define RADAR_ST_CHASSIS_SPIN     0x04U
#define RADAR_ST_IMU_OK           0x08U
#define RADAR_ST_CAN_OK           0x10U
#define RADAR_ST_RC_OK            0x20U

/* 0x84 faults (u16, 非零即禁动) */
#define RADAR_FAULT_NONE          0x0000U
#define RADAR_FAULT_IMU           0x0001U
#define RADAR_FAULT_CAN           0x0002U
#define RADAR_FAULT_RC            0x0004U
#define RADAR_FAULT_ESTOP         0x0008U
#define RADAR_FAULT_TIMEOUT       0x0010U
#define RADAR_FAULT_REJECT        0x0020U
#define RADAR_FAULT_ENCODER       0x0040U
#define RADAR_FAULT_LIMIT_TEMP    0x0080U

typedef struct {
    uint32_t now_ms;
    float    vx_chassis_mps;      /* 底盘系实测前向速度 (m/s, +X 前) */
    float    vy_chassis_mps;      /* 底盘系实测左向速度 (m/s, +Y 左) */
    float    wz_chassis_rads;     /* 底盘系实测角速度 (rad/s, CCW 正) */
    float    odom_x_m;            /* 世界系轮式里程计 X (m) */
    float    odom_y_m;            /* 世界系轮式里程计 Y (m) */
    float    chassis_yaw_rad;     /* 底盘世界航向角 (rad, [-pi, pi]) */
    float    gimbal_rel_yaw_rad;  /* 云台相对底盘角 theta_rel (rad, [-pi, pi]) */
    float    gimbal_rel_vel_rads; /* 大 Yaw 相对角速度 omega_rel (rad/s) */
    float    gimbal_world_w_rads; /* 云台惯性角速度 gimbal_w (rad/s) */
    float    chassis_world_w_rads;/* 底盘惯性角速度 chassis_w (rad/s) */

    robot_mode_t rmode;
    uint8_t  chassis_ready_drive;
    uint8_t  imu_ok;
    uint8_t  can_ok;
    uint8_t  rc_ok;
    uint8_t  encoder_ok;
    uint8_t  limit_or_overtemp;
} radar_telemetry_in_t;

typedef struct {
    /* 当前生效指令 (ROS REP-103) */
    uint8_t  in_radar_gear;
    uint8_t  stop_handshake_ok;
    uint8_t  active_mode;         /* 0=STOP, 1=HOLD, 2=PATROL */
    uint8_t  indep_spin;          /* 1=底盘独立自转生效 (bit1) */
    uint8_t  echo_seq;
    uint8_t  hold_latch_req;      /* 边沿标志：进入 HOLD 时锁一次世界航向 */

    float    vx_gimbal_mps;
    float    vy_gimbal_mps;
    float    chassis_rate_rads;
    float    patrol_rate_rads;

    uint16_t active_ttl_ms;
    uint16_t faults;
    uint8_t  proto_robot_mode;    /* 0..5 */
    uint8_t  status_flags;

    uint32_t last_rx_ms;
    uint32_t rx_frames;
    uint32_t rx_rejects;
    uint32_t tx_odom_frames;
    uint32_t tx_yaw_frames;
} radar_state_t;

extern volatile radar_state_t g_radar_state;

void     Radar_Init(void);
uint32_t Radar_GetTimeUs(void);

/* 由 vision_comm 解析器在 CRC 校验通过后回调 (raw_frame 指向 0xA5 帧头) */
void     Radar_OnRxFrame(const uint8_t *raw_frame, size_t frame_len, uint32_t now_ms);

/* 拆分为两阶段：先同步挡位与硬件状态 -> 消费 USB 新帧 -> 最后判定 TTL 超时与汇总标志 */
void     Radar_SyncGearAndHw(const radar_telemetry_in_t *in);
void     Radar_FinalizeStatus(void);

/* 兼容入口：单步执行同步与超时判定 */
void     Radar_Update(const radar_telemetry_in_t *in);

/* 打包 0x83 (40 B) / 0x84 (32 B) 到 out_buf，返回写入字节数 */
size_t   Radar_BuildTx83(uint8_t *out_buf, size_t cap);
size_t   Radar_BuildTx84(uint8_t *out_buf, size_t cap);
void     Radar_CommitTx(uint8_t sent_83, uint8_t sent_84);

static inline int Radar_IsMotionActive(void)
{
    return (g_radar_state.in_radar_gear != 0U &&
            g_radar_state.active_mode != RADAR_MODE_STOP &&
            g_radar_state.faults == RADAR_FAULT_NONE);
}

static inline int Radar_ConsumeHoldLatch(void)
{
    if (g_radar_state.hold_latch_req != 0U) {
        g_radar_state.hold_latch_req = 0U;
        return 1;
    }
    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_RADAR_COMM_H */
