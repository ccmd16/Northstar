#ifndef STM32_PLAY_FRICTION_CTRL_H
#define STM32_PLAY_FRICTION_CTRL_H

#include "main.h"
#include "robot_mode.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*两台RM3510由820R电调驱动，共用CAN2的0x200命令帧*/
#define FRIC_RX_ID_0        0x201U
#define FRIC_RX_ID_1        0x202U
#define FRIC_TX_ID          0x200U
#define FRIC_TX_BUFFER      FDCAN_TX_BUFFER1

typedef struct {
    uint8_t  enable;               /*摩擦轮总开关*/
    uint8_t  feeder_interlock;     /*关闭达速联锁时禁止自动供弹*/
    int8_t   dir[2];               /*两轮旋转方向*/
    float    target_rpm;           /*目标转速幅值*/
    float    ramp_up_rpm_s;        /* 软启动斜坡加速度 (RPM/s)，防 24V 电源浪涌 */
    float    ramp_down_rpm_s;      /* 停转斜坡减速度 (RPM/s) */
    float    ready_ratio;          /*达速联锁比例*/
    uint32_t ready_hold_ms;        /* 连续达速确认时间 (ms，默认 150 ms) */

    float    kp;                   /* 速度环 P */
    float    ki;                   /* 速度环 I */
    float    kv_ff;                /* 转速前馈 raw / RPM */
    float    imax;                 /* 积分限幅 (raw) */
    int16_t  cmd_max;              /*电调原始指令限幅*/
    int16_t  brake_max;            /* 主动减速最大反向电流 (raw) */
} friction_cfg_t;

typedef struct {
    uint32_t rx_frames[2];
    uint32_t last_rx_ms[2];
    uint32_t tx_errors;
    uint16_t angle[2];
    int16_t  rpm[2];
    float    rpm_lpf[2];
    uint8_t  online[2];

    float    ramp_rpm;             /* 当前斜坡目标幅值 (RPM) */
    float    target_rpm[2];        /* 各轮带符号目标转速 (RPM) */
    float    integral[2];
    int16_t  cmd[2];

    uint8_t  spinning;             /* 1=正在目标运转 */
    uint8_t  ready_to_fire;        /*双轮在线且已达速*/
    uint32_t ready_since_ms;
    const char *fault;
} friction_diag_t;

extern volatile friction_cfg_t  g_friction_cfg;
extern volatile friction_diag_t g_friction_diag;

void Friction_Init(void);

/* 由 gimbal_ctrl.c 的 CAN2 RX_FIFO0 接收循环转发 0x201 / 0x202 帧 */
void Friction_OnCanRx(uint32_t std_id, const uint8_t data[8], uint32_t now_ms);

/*执行双轮速度闭环与启停控制*/
void Friction_Update(FDCAN_HandleTypeDef *can2,
                     uint32_t now_ms,
                     robot_mode_t rmode,
                     int chassis_drive_active,
                     int hard_estop);

static inline int Friction_IsReadyToFire(void)
{
    return g_friction_cfg.enable && g_friction_cfg.feeder_interlock &&
           g_friction_diag.spinning && g_friction_diag.ready_to_fire;
}

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_FRICTION_CTRL_H */
