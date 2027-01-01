#ifndef CHASSIS_LED_H
#define CHASSIS_LED_H

#include <stdint.h>
#include "status_led.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_LED_JAM_HOLD_MS 600U

enum
{
    CHASSIS_LED_STATE_WAIT     = 0U,
    CHASSIS_LED_STATE_READY    = 1U,
    CHASSIS_LED_STATE_RC_DRIVE = 6U,
    CHASSIS_LED_STATE_AUTOTUNE = 8U
};

enum
{
    CHASSIS_LED_MODE_SAFE         = 0U,
    CHASSIS_LED_MODE_NORMAL       = 1U,
    CHASSIS_LED_MODE_SPINTOP      = 2U,
    CHASSIS_LED_MODE_RADAR_DRIVE  = 3U,
    CHASSIS_LED_MODE_NORMAL_TRACK = 5U,
    CHASSIS_LED_MODE_TRACK_FIRE   = 7U,
    CHASSIS_LED_MODE_MANUAL_FEED  = 8U
};

enum
{
    CHASSIS_LED_CRUISE_OFF      = 0U,
    CHASSIS_LED_CRUISE_TRACKING = 1U,
    CHASSIS_LED_CRUISE_HOLD     = 2U,
    CHASSIS_LED_CRUISE_SWEEP    = 3U
};

enum
{
    CHASSIS_LED_CAL_NONE  = 0U,
    CHASSIS_LED_CAL_IDLE  = 1U,
    CHASSIS_LED_CAL_WAIT  = 2U,
    CHASSIS_LED_CAL_LEVEL = 3U,
    CHASSIS_LED_CAL_RUN   = 4U,
    CHASSIS_LED_CAL_DONE  = 5U,
    CHASSIS_LED_CAL_ABORT = 6U
};

typedef enum
{
    CHASSIS_LED_BOOT_TEST = 0,
    CHASSIS_LED_BOOT_WDG,
    CHASSIS_LED_CAL_ST_IDLE,
    CHASSIS_LED_CAL_ST_WAIT,
    CHASSIS_LED_CAL_ST_ACTIVE,
    CHASSIS_LED_CAL_ST_DONE,
    CHASSIS_LED_CAL_ST_ABORT,
    CHASSIS_LED_WAIT_CAN1_BUSOFF,
    CHASSIS_LED_WAIT_IMU_MAG,
    CHASSIS_LED_WAIT_IMU_OFFLINE,
    CHASSIS_LED_WAIT_IMU_ATTITUDE,
    CHASSIS_LED_READY_RC_UART_ERR,
    CHASSIS_LED_READY_RC_OFFLINE,
    CHASSIS_LED_READY_WAIT_SAFE_SW,
    CHASSIS_LED_READY_RC_DISABLED,
    CHASSIS_LED_READY_SAFE_CORE_WARN,
    CHASSIS_LED_READY_SAFE_NO_SHOOTER,
    CHASSIS_LED_READY_SAFE_ALL_OK,
    CHASSIS_LED_RUN_AUTOTUNE_BRAKE,
    CHASSIS_LED_RUN_AUTOTUNE,
    CHASSIS_LED_RUN_NORMAL,
    CHASSIS_LED_RUN_SPINTOP,
    CHASSIS_LED_RUN_VISION_LOCK,
    CHASSIS_LED_RUN_VISION_HOLD,
    CHASSIS_LED_RUN_VISION_CRUISE,
    CHASSIS_LED_RUN_FIRE_JAM,
    CHASSIS_LED_RUN_FIRE_FEEDING,
    CHASSIS_LED_RUN_FIRE_ARMED,
    CHASSIS_LED_RUN_FIRE_SPINUP,
    CHASSIS_LED_RUN_MANFEED_JAM,
    CHASSIS_LED_RUN_MANFEED_ACTIVE,
    CHASSIS_LED_RUN_MANFEED_SPINUP,
    CHASSIS_LED_RUN_RADAR_SPIN,
    CHASSIS_LED_RUN_RADAR_ACTIVE,
    CHASSIS_LED_RUN_RADAR_IDLE
} chassis_led_code_t;

typedef enum
{
    CHASSIS_LED_ALERT_NONE = 0,
    CHASSIS_LED_ALERT_CAL_ERR,
    CHASSIS_LED_ALERT_WHEEL_HOT,
    CHASSIS_LED_ALERT_SHOOTER_OFFLINE,
    CHASSIS_LED_ALERT_GIMBAL_CRIT,
    CHASSIS_LED_ALERT_WHEEL_OFFLINE,
    CHASSIS_LED_ALERT_YAW,
    CHASSIS_LED_ALERT_PITCH_CAN2,
    CHASSIS_LED_ALERT_RADAR_FAULT
} chassis_led_alert_t;

typedef struct
{
    uint32_t now_ms;
    uint8_t  chassis_state;
    uint8_t  robot_mode;
    uint8_t  can1_bus_off;
    uint8_t  can2_bus_off;
    uint8_t  imu_online;
    uint8_t  imu_attitude_ok;
    uint8_t  imu_mag_aiding;
    uint8_t  rc_uart_ready;
    uint8_t  rc_online;
    uint8_t  rc_safe_seen;
    uint8_t  rc_cfg_enable;
    uint8_t  wheels_online_count;
    uint8_t  wheels_hot;
    uint8_t  yaw_ok;
    uint8_t  yaw_fault;
    uint8_t  pitch_online;
    uint8_t  pitch_fault;
    uint8_t  fric_online;
    uint8_t  fric_ready;
    uint8_t  feeder_online;
    uint8_t  feeder_active;
    uint8_t  feeder_recovering;
    uint8_t  vision_tracking;
    uint8_t  cruise_phase;
    uint8_t  radar_active;
    uint8_t  radar_indep_spin;
    uint16_t radar_faults;
    uint8_t  autotune_braking;
    uint8_t  cal_state;
    uint8_t  cal_error;
} chassis_led_input_t;

typedef struct
{
    status_led_t        engine;
    chassis_led_code_t  code;
    chassis_led_alert_t alert;
    uint32_t            jam_start_ms;
    uint8_t             boot_wdg;
    uint8_t             jam_latched;
    uint8_t             jam_min_done;
    uint8_t             prev_recovering;
} chassis_led_t;

void ChassisLed_Init(chassis_led_t *ctx, uint32_t now_ms, uint8_t wdg_reset);
uint32_t ChassisLed_Update(chassis_led_t *ctx, const chassis_led_input_t *in);
chassis_led_code_t ChassisLed_GetCode(const chassis_led_t *ctx);
chassis_led_alert_t ChassisLed_GetAlert(const chassis_led_t *ctx);
const char *ChassisLed_CodeName(chassis_led_code_t code);
const char *ChassisLed_AlertName(chassis_led_alert_t alert);

#ifdef __cplusplus
}
#endif

#endif
