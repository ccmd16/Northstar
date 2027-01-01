#ifndef STM32_PLAY_DM_MOTOR_H
#define STM32_PLAY_DM_MOTOR_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DM_MST_ID             0U
#define DM_REG_COUNT          5U
#define DM_FEEDBACK_MS        150U
#define DM_ENABLE_MS          100U
#define DM_STATUS_MS          20U
#define DM_READY_FRAMES       1U

enum {
    DM_PHASE_OFF      = 0U,
    DM_PHASE_ENABLING = 1U,
    DM_PHASE_RUNNING  = 2U
};

typedef struct {
    uint8_t  esc_id;
    uint8_t  bus_idx;          /* 0 = FDCAN1, 1 = FDCAN2 */
    uint32_t tx_buffer;

    uint32_t rx_frames;
    uint32_t bad_frames;
    uint32_t tx_errors;
    uint32_t enables;
    uint32_t controls;

    uint32_t tx_ms;
    uint32_t status_ms;
    uint32_t start_ms;
    uint32_t control_ms;
    uint32_t disable_ms;
    uint32_t retry_until_ms;
    uint32_t timeout_ticks;

    uint16_t pos_raw;
    uint16_t vel_raw;
    uint16_t torque_raw;
    uint8_t  mos_temp;
    uint8_t  coil_temp;

    uint8_t  phase;            /* DM_PHASE_* */
    uint8_t  motor_state;      /* 0=失能, 1=使能, >1=故障 */
    uint8_t  status_seen;
    uint8_t  ever_seen;
    uint8_t  angle_good;
    uint8_t  checked;          /* 5 = 全部寄存器校验通过 */
    uint8_t  timeout_write;    /* 0=无需写, 1=待写, 2=已临时写入 */
    uint8_t  disable_req;      /* 0=无, 1=立即发失能, 2=周期重发失能 */
    uint8_t  online;
    uint8_t  ok;
    uint8_t  retry_wait;
    uint8_t  enable_fails;

    float    pmax;
    float    vmax;
    float    tmax;
    float    speed;            /* 电机角速度 (rad/s) */
    float    torque;           /* 电机反馈力矩 (Nm) */
} dm_motor_t;

void DM_Motor_Init(dm_motor_t *m,
                   uint8_t esc_id,
                   uint32_t tx_buffer,
                   uint8_t bus_idx,
                   float pmax,
                   float vmax,
                   float tmax);
void DM_Motor_CheckTimeout(dm_motor_t *m, uint32_t now_ms, int bus_off);

/* 解析达妙 MIT 反馈帧 (MST_ID=0x000)；返回 1 表示本电机有效帧 */
int  DM_Motor_OnRxFrame(dm_motor_t *m,
                        const uint8_t data[8],
                        uint32_t now_ms,
                        uint8_t *out_is_mit);

/* 评估在线与使能状态机（无冷却罚站，支持运行期自动清错重使能）；返回 m->ok */
int  DM_Motor_EvalState(dm_motor_t *m,
                        uint32_t now_ms,
                        int *out_just_enabled);

void DM_Motor_RequestDisable(dm_motor_t *m, FDCAN_HandleTypeDef *can);

/* 下发非运行态帧（失能 0xFD / 清错 0xFB / 使能 0xFC / 状态查询 0xCC） */
void DM_Motor_ServiceIdleTx(dm_motor_t *m,
                            FDCAN_HandleTypeDef *can,
                            uint32_t now_ms,
                            int bus_off,
                            int drive_enable);

/* 运行态下发 20kHz 硬件 MIT 帧 (Kp=0) */
int  DM_Motor_SendMit(dm_motor_t *m,
                      FDCAN_HandleTypeDef *can,
                      uint32_t now_ms,
                      int bus_off,
                      float v_des,
                      float kd,
                      float t_cmd);

#ifdef __cplusplus
}
#endif

#endif /* STM32_PLAY_DM_MOTOR_H */
