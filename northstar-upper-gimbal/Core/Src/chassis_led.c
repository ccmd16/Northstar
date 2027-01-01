#include "chassis_led.h"

#include <stddef.h>

static int is_fire_mode(uint8_t mode)
{
    return mode == CHASSIS_LED_MODE_TRACK_FIRE || mode == CHASSIS_LED_MODE_MANUAL_FEED;
}

static int is_track_mode(uint8_t mode)
{
    return mode == CHASSIS_LED_MODE_NORMAL_TRACK || mode == CHASSIS_LED_MODE_TRACK_FIRE;
}

static void update_jam_latch(chassis_led_t *ctx, const chassis_led_input_t *in)
{
    const int in_fire_run = (in->chassis_state == CHASSIS_LED_STATE_RC_DRIVE) &&
                            is_fire_mode(in->robot_mode);
    const uint8_t rec = in->feeder_recovering ? 1U : 0U;

    if (!in_fire_run)
    {
        ctx->jam_latched     = 0U;
        ctx->jam_min_done    = 0U;
        ctx->prev_recovering = 0U;
        return;
    }

    if (rec)
    {
        if (!ctx->jam_latched || !ctx->prev_recovering)
        {
            ctx->jam_latched  = 1U;
            ctx->jam_min_done = 0U;
            ctx->jam_start_ms = in->now_ms;
        }
        else if (!ctx->jam_min_done &&
                 (uint32_t)(in->now_ms - ctx->jam_start_ms) >= CHASSIS_LED_JAM_HOLD_MS)
        {
            ctx->jam_min_done = 1U;
        }
    }
    else if (ctx->jam_latched)
    {
        if (ctx->jam_min_done ||
            (uint32_t)(in->now_ms - ctx->jam_start_ms) >= CHASSIS_LED_JAM_HOLD_MS)
        {
            ctx->jam_latched  = 0U;
            ctx->jam_min_done = 0U;
        }
    }
    ctx->prev_recovering = rec;
}

static void resolve_calibration(const chassis_led_input_t *in,
                                chassis_led_code_t *code,
                                chassis_led_alert_t *alert,
                                status_led_effect_t *effect)
{
    switch (in->cal_state)
    {
    case CHASSIS_LED_CAL_IDLE:
        *code = CHASSIS_LED_CAL_ST_IDLE;
        if (in->cal_error)
        {
            *alert  = CHASSIS_LED_ALERT_CAL_ERR;
            *effect = (status_led_effect_t){
                .pattern   = STATUS_LED_OVERLAY_N,
                .primary   = STATUS_LED_ICE_BLUE,
                .secondary = STATUS_LED_YELLOW,
                .flashes   = 1U
            };
        }
        else
        {
            *effect = (status_led_effect_t){
                .pattern = STATUS_LED_BREATHE,
                .primary = STATUS_LED_ICE_BLUE
            };
        }
        break;
    case CHASSIS_LED_CAL_WAIT:
        *code   = CHASSIS_LED_CAL_ST_WAIT;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_SLOW_BLINK,
            .primary = STATUS_LED_WHITE
        };
        break;
    case CHASSIS_LED_CAL_LEVEL:
    case CHASSIS_LED_CAL_RUN:
        *code   = CHASSIS_LED_CAL_ST_ACTIVE;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_FAST_BLINK,
            .primary = STATUS_LED_AMBER
        };
        break;
    case CHASSIS_LED_CAL_DONE:
        *code   = CHASSIS_LED_CAL_ST_DONE;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_SLOW_BLINK,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_WHITE
        };
        break;
    case CHASSIS_LED_CAL_ABORT:
    default:
        *code   = CHASSIS_LED_CAL_ST_ABORT;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_FAST_BLINK,
            .primary   = STATUS_LED_RED,
            .secondary = STATUS_LED_WHITE
        };
        break;
    }
}

static void resolve_wait(const chassis_led_input_t *in,
                         chassis_led_code_t *code,
                         status_led_effect_t *effect)
{
    if (in->can1_bus_off)
    {
        *code   = CHASSIS_LED_WAIT_CAN1_BUSOFF;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_FAST_BLINK,
            .primary = STATUS_LED_RED
        };
    }
    else if (in->imu_mag_aiding)
    {
        *code   = CHASSIS_LED_WAIT_IMU_MAG;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_CODE_N,
            .primary = STATUS_LED_RED,
            .flashes = 2U
        };
    }
    else if (!in->imu_online)
    {
        *code   = CHASSIS_LED_WAIT_IMU_OFFLINE;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_CODE_N,
            .primary = STATUS_LED_RED,
            .flashes = 1U
        };
    }
    else if (!in->imu_attitude_ok)
    {
        *code   = CHASSIS_LED_WAIT_IMU_ATTITUDE;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_CODE_N,
            .primary = STATUS_LED_RED,
            .flashes = 3U
        };
    }
    else
    {
        *code   = CHASSIS_LED_WAIT_CAN1_BUSOFF;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_FAST_BLINK,
            .primary = STATUS_LED_RED
        };
    }
}

static void resolve_ready(const chassis_led_input_t *in,
                          chassis_led_code_t *code,
                          chassis_led_alert_t *alert,
                          status_led_effect_t *effect)
{
    if (!in->rc_uart_ready)
    {
        *code   = CHASSIS_LED_READY_RC_UART_ERR;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_SLOW_BLINK,
            .primary   = STATUS_LED_YELLOW,
            .secondary = STATUS_LED_RED
        };
        return;
    }
    if (!in->rc_online)
    {
        *code   = CHASSIS_LED_READY_RC_OFFLINE;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_BREATHE,
            .primary = STATUS_LED_DIM_WHITE
        };
        return;
    }
    if (!in->rc_safe_seen)
    {
        *code   = CHASSIS_LED_READY_WAIT_SAFE_SW;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_DOUBLE_FLASH,
            .primary = STATUS_LED_YELLOW
        };
        return;
    }
    if (!in->rc_cfg_enable)
    {
        *code   = CHASSIS_LED_READY_RC_DISABLED;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_SLOW_BLINK,
            .primary   = STATUS_LED_BLUE,
            .secondary = STATUS_LED_MAGENTA
        };
        return;
    }

    if (in->wheels_hot)
    {
        *code   = CHASSIS_LED_READY_SAFE_CORE_WARN;
        *alert  = CHASSIS_LED_ALERT_WHEEL_HOT;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_OVERLAY_N,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_RED,
            .flashes   = 1U
        };
    }
    else if (in->wheels_online_count < 4U)
    {
        *code   = CHASSIS_LED_READY_SAFE_CORE_WARN;
        *alert  = CHASSIS_LED_ALERT_WHEEL_OFFLINE;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_OVERLAY_N,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_YELLOW,
            .flashes   = 1U
        };
    }
    else if (!in->yaw_ok || in->yaw_fault)
    {
        *code   = CHASSIS_LED_READY_SAFE_CORE_WARN;
        *alert  = CHASSIS_LED_ALERT_YAW;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_OVERLAY_N,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_YELLOW,
            .flashes   = 2U
        };
    }
    else if (in->can2_bus_off || !in->pitch_online || in->pitch_fault)
    {
        *code   = CHASSIS_LED_READY_SAFE_CORE_WARN;
        *alert  = CHASSIS_LED_ALERT_PITCH_CAN2;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_OVERLAY_N,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_YELLOW,
            .flashes   = 3U
        };
    }
    else if (!in->fric_online || !in->feeder_online)
    {
        *code   = CHASSIS_LED_READY_SAFE_NO_SHOOTER;
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_BLIP,
            .primary   = STATUS_LED_GREEN,
            .secondary = STATUS_LED_WHITE
        };
    }
    else
    {
        *code   = CHASSIS_LED_READY_SAFE_ALL_OK;
        *effect = (status_led_effect_t){
            .pattern = STATUS_LED_BREATHE,
            .primary = STATUS_LED_GREEN
        };
    }
}

static void apply_runtime_overlay(const chassis_led_input_t *in,
                                  uint32_t base_color,
                                  chassis_led_alert_t *alert,
                                  status_led_effect_t *effect)
{
    const int fire = is_fire_mode(in->robot_mode);
    const int track_or_fire = is_track_mode(in->robot_mode) || fire;
    const int gimbal_bad = !in->yaw_ok || in->yaw_fault || !in->pitch_online || in->pitch_fault;

    uint32_t overlay_color = 0U;
    uint8_t  flashes       = 0U;

    if (in->wheels_hot)
    {
        *alert        = CHASSIS_LED_ALERT_WHEEL_HOT;
        overlay_color = STATUS_LED_RED;
        flashes       = 1U;
    }
    else if (fire && (!in->fric_online || !in->feeder_online))
    {
        *alert        = CHASSIS_LED_ALERT_SHOOTER_OFFLINE;
        overlay_color = STATUS_LED_RED;
        flashes       = 2U;
    }
    else if (in->can2_bus_off || (track_or_fire && gimbal_bad))
    {
        *alert        = CHASSIS_LED_ALERT_GIMBAL_CRIT;
        overlay_color = STATUS_LED_RED;
        flashes       = 3U;
    }
    else if (in->wheels_online_count < 4U)
    {
        *alert        = CHASSIS_LED_ALERT_WHEEL_OFFLINE;
        overlay_color = STATUS_LED_YELLOW;
        flashes       = 1U;
    }
    else if (!in->yaw_ok || in->yaw_fault)
    {
        *alert        = CHASSIS_LED_ALERT_YAW;
        overlay_color = STATUS_LED_YELLOW;
        flashes       = 2U;
    }
    else if (!in->pitch_online || in->pitch_fault)
    {
        *alert        = CHASSIS_LED_ALERT_PITCH_CAN2;
        overlay_color = STATUS_LED_YELLOW;
        flashes       = 3U;
    }
    else if (in->robot_mode == CHASSIS_LED_MODE_RADAR_DRIVE && in->radar_faults != 0U)
    {
        *alert        = CHASSIS_LED_ALERT_RADAR_FAULT;
        overlay_color = STATUS_LED_YELLOW;
        flashes       = 4U;
    }

    if (flashes != 0U)
    {
        *effect = (status_led_effect_t){
            .pattern   = STATUS_LED_OVERLAY_N,
            .primary   = base_color,
            .secondary = overlay_color,
            .flashes   = flashes
        };
    }
}

static void resolve_running(const chassis_led_t *ctx,
                            const chassis_led_input_t *in,
                            chassis_led_code_t *code,
                            chassis_led_alert_t *alert,
                            status_led_effect_t *effect)
{
    uint32_t base_color = STATUS_LED_CYAN;
    int suppress_overlay = 0;

    if (in->chassis_state == CHASSIS_LED_STATE_AUTOTUNE)
    {
        base_color = STATUS_LED_AMBER;
        if (in->autotune_braking)
        {
            *code   = CHASSIS_LED_RUN_AUTOTUNE_BRAKE;
            *effect = (status_led_effect_t){
                .pattern   = STATUS_LED_FAST_BLINK,
                .primary   = STATUS_LED_AMBER,
                .secondary = STATUS_LED_WHITE
            };
        }
        else
        {
            *code   = CHASSIS_LED_RUN_AUTOTUNE;
            *effect = (status_led_effect_t){
                .pattern = STATUS_LED_FAST_BLINK,
                .primary = STATUS_LED_AMBER
            };
        }
    }
    else
    {
        switch (in->robot_mode)
        {
        case CHASSIS_LED_MODE_SPINTOP:
            base_color = STATUS_LED_CYAN;
            *code      = CHASSIS_LED_RUN_SPINTOP;
            *effect    = (status_led_effect_t){
                .pattern = STATUS_LED_FAST_BLINK,
                .primary = STATUS_LED_CYAN
            };
            break;
        case CHASSIS_LED_MODE_NORMAL_TRACK:
            base_color = STATUS_LED_MAGENTA;
            if (in->cruise_phase == CHASSIS_LED_CRUISE_TRACKING || in->vision_tracking)
            {
                *code   = CHASSIS_LED_RUN_VISION_LOCK;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SOLID,
                    .primary = STATUS_LED_MAGENTA
                };
            }
            else if (in->cruise_phase == CHASSIS_LED_CRUISE_HOLD)
            {
                *code   = CHASSIS_LED_RUN_VISION_HOLD;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_DOUBLE_FLASH,
                    .primary = STATUS_LED_MAGENTA
                };
            }
            else
            {
                *code   = CHASSIS_LED_RUN_VISION_CRUISE;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SLOW_BLINK,
                    .primary = STATUS_LED_MAGENTA
                };
            }
            break;
        case CHASSIS_LED_MODE_TRACK_FIRE:
            base_color = STATUS_LED_ORANGE;
            if (ctx->jam_latched)
            {
                *code            = CHASSIS_LED_RUN_FIRE_JAM;
                suppress_overlay = 1;
                *effect          = (status_led_effect_t){
                    .pattern   = STATUS_LED_FAST_BLINK,
                    .primary   = STATUS_LED_ORANGE,
                    .secondary = STATUS_LED_RED
                };
            }
            else if (in->fric_ready && in->vision_tracking && in->feeder_active)
            {
                *code   = CHASSIS_LED_RUN_FIRE_FEEDING;
                *effect = (status_led_effect_t){
                    .pattern   = STATUS_LED_STROBE,
                    .primary   = STATUS_LED_ORANGE,
                    .secondary = STATUS_LED_WHITE
                };
            }
            else if (in->fric_ready)
            {
                *code   = CHASSIS_LED_RUN_FIRE_ARMED;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SOLID,
                    .primary = STATUS_LED_ORANGE
                };
            }
            else
            {
                *code   = CHASSIS_LED_RUN_FIRE_SPINUP;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SLOW_BLINK,
                    .primary = STATUS_LED_ORANGE
                };
            }
            break;
        case CHASSIS_LED_MODE_MANUAL_FEED:
            base_color = STATUS_LED_CYAN;
            if (ctx->jam_latched)
            {
                *code            = CHASSIS_LED_RUN_MANFEED_JAM;
                suppress_overlay = 1;
                *effect          = (status_led_effect_t){
                    .pattern   = STATUS_LED_FAST_BLINK,
                    .primary   = STATUS_LED_WHITE,
                    .secondary = STATUS_LED_RED
                };
            }
            else if (in->fric_ready)
            {
                *code   = CHASSIS_LED_RUN_MANFEED_ACTIVE;
                *effect = (status_led_effect_t){
                    .pattern   = STATUS_LED_SLOW_BLINK,
                    .primary   = STATUS_LED_CYAN,
                    .secondary = STATUS_LED_WHITE
                };
            }
            else
            {
                *code   = CHASSIS_LED_RUN_MANFEED_SPINUP;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SLOW_BLINK,
                    .primary = STATUS_LED_WHITE
                };
            }
            break;
        case CHASSIS_LED_MODE_RADAR_DRIVE:
            base_color = STATUS_LED_BLUE;
            if (in->radar_active && in->radar_indep_spin)
            {
                *code   = CHASSIS_LED_RUN_RADAR_SPIN;
                *effect = (status_led_effect_t){
                    .pattern   = STATUS_LED_FAST_BLINK,
                    .primary   = STATUS_LED_BLUE,
                    .secondary = STATUS_LED_CYAN
                };
            }
            else if (in->radar_active)
            {
                *code   = CHASSIS_LED_RUN_RADAR_ACTIVE;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SOLID,
                    .primary = STATUS_LED_BLUE
                };
            }
            else
            {
                *code   = CHASSIS_LED_RUN_RADAR_IDLE;
                *effect = (status_led_effect_t){
                    .pattern = STATUS_LED_SLOW_BLINK,
                    .primary = STATUS_LED_BLUE
                };
            }
            break;
        case CHASSIS_LED_MODE_NORMAL:
        default:
            base_color = STATUS_LED_CYAN;
            *code      = CHASSIS_LED_RUN_NORMAL;
            *effect    = (status_led_effect_t){
                .pattern = STATUS_LED_SOLID,
                .primary = STATUS_LED_CYAN
            };
            break;
        }
    }

    if (!suppress_overlay)
    {
        apply_runtime_overlay(in, base_color, alert, effect);
    }
}

void ChassisLed_Init(chassis_led_t *ctx, uint32_t now_ms, uint8_t wdg_reset)
{
    *ctx = (chassis_led_t){
        .code     = wdg_reset ? CHASSIS_LED_BOOT_WDG : CHASSIS_LED_BOOT_TEST,
        .alert    = CHASSIS_LED_ALERT_NONE,
        .boot_wdg = wdg_reset ? 1U : 0U
    };
    StatusLed_Init(&ctx->engine, now_ms, wdg_reset);
}

uint32_t ChassisLed_Update(chassis_led_t *ctx, const chassis_led_input_t *in)
{
    update_jam_latch(ctx, in);

    chassis_led_code_t  code   = CHASSIS_LED_WAIT_CAN1_BUSOFF;
    chassis_led_alert_t alert  = CHASSIS_LED_ALERT_NONE;
    status_led_effect_t effect = {0};

    if (in->cal_state != CHASSIS_LED_CAL_NONE)
    {
        resolve_calibration(in, &code, &alert, &effect);
    }
    else if (in->chassis_state == CHASSIS_LED_STATE_WAIT)
    {
        resolve_wait(in, &code, &effect);
    }
    else if (in->chassis_state == CHASSIS_LED_STATE_READY)
    {
        resolve_ready(in, &code, &alert, &effect);
    }
    else
    {
        resolve_running(ctx, in, &code, &alert, &effect);
    }

    uint32_t rgb = StatusLed_Update(&ctx->engine, in->now_ms, &effect);
    if (ctx->engine.startup_ms != 0U)
    {
        ctx->code  = ctx->boot_wdg ? CHASSIS_LED_BOOT_WDG : CHASSIS_LED_BOOT_TEST;
        ctx->alert = CHASSIS_LED_ALERT_NONE;
    }
    else
    {
        ctx->code  = code;
        ctx->alert = alert;
    }
    return rgb;
}

chassis_led_code_t ChassisLed_GetCode(const chassis_led_t *ctx)
{
    return ctx ? ctx->code : CHASSIS_LED_WAIT_CAN1_BUSOFF;
}

chassis_led_alert_t ChassisLed_GetAlert(const chassis_led_t *ctx)
{
    return ctx ? ctx->alert : CHASSIS_LED_ALERT_NONE;
}

const char *ChassisLed_CodeName(chassis_led_code_t code)
{
    static const char *const names[] = {
        [CHASSIS_LED_BOOT_TEST]             = "BOOT_TEST",
        [CHASSIS_LED_BOOT_WDG]              = "BOOT_WDG",
        [CHASSIS_LED_CAL_ST_IDLE]           = "CAL_IDLE",
        [CHASSIS_LED_CAL_ST_WAIT]           = "CAL_WAIT",
        [CHASSIS_LED_CAL_ST_ACTIVE]         = "CAL_ACTIVE",
        [CHASSIS_LED_CAL_ST_DONE]           = "CAL_DONE",
        [CHASSIS_LED_CAL_ST_ABORT]          = "CAL_ABORT",
        [CHASSIS_LED_WAIT_CAN1_BUSOFF]      = "WAIT_CAN1",
        [CHASSIS_LED_WAIT_IMU_MAG]          = "WAIT_IMU_MAG",
        [CHASSIS_LED_WAIT_IMU_OFFLINE]      = "WAIT_IMU_OFF",
        [CHASSIS_LED_WAIT_IMU_ATTITUDE]     = "WAIT_IMU_ATT",
        [CHASSIS_LED_READY_RC_UART_ERR]     = "RDY_RC_UART",
        [CHASSIS_LED_READY_RC_OFFLINE]      = "RDY_RC_OFF",
        [CHASSIS_LED_READY_WAIT_SAFE_SW]    = "RDY_WAIT_SAFE",
        [CHASSIS_LED_READY_RC_DISABLED]     = "RDY_RC_DIS",
        [CHASSIS_LED_READY_SAFE_CORE_WARN]  = "RDY_CORE_WARN",
        [CHASSIS_LED_READY_SAFE_NO_SHOOTER] = "RDY_NO_SHOOT",
        [CHASSIS_LED_READY_SAFE_ALL_OK]     = "RDY_ALL_OK",
        [CHASSIS_LED_RUN_AUTOTUNE_BRAKE]    = "RUN_AT_BRAKE",
        [CHASSIS_LED_RUN_AUTOTUNE]          = "RUN_AUTOTUNE",
        [CHASSIS_LED_RUN_NORMAL]            = "RUN_NORMAL",
        [CHASSIS_LED_RUN_SPINTOP]           = "RUN_SPINTOP",
        [CHASSIS_LED_RUN_VISION_LOCK]       = "RUN_VIS_LOCK",
        [CHASSIS_LED_RUN_VISION_HOLD]       = "RUN_VIS_HOLD",
        [CHASSIS_LED_RUN_VISION_CRUISE]     = "RUN_VIS_CRUISE",
        [CHASSIS_LED_RUN_FIRE_JAM]          = "RUN_FIRE_JAM",
        [CHASSIS_LED_RUN_FIRE_FEEDING]      = "RUN_FIRE_FEED",
        [CHASSIS_LED_RUN_FIRE_ARMED]        = "RUN_FIRE_ARM",
        [CHASSIS_LED_RUN_FIRE_SPINUP]       = "RUN_FIRE_SPIN",
        [CHASSIS_LED_RUN_MANFEED_JAM]       = "RUN_MANF_JAM",
        [CHASSIS_LED_RUN_MANFEED_ACTIVE]    = "RUN_MANF_ACT",
        [CHASSIS_LED_RUN_MANFEED_SPINUP]    = "RUN_MANF_SPIN",
        [CHASSIS_LED_RUN_RADAR_SPIN]        = "RUN_RAD_SPIN",
        [CHASSIS_LED_RUN_RADAR_ACTIVE]      = "RUN_RAD_ACT",
        [CHASSIS_LED_RUN_RADAR_IDLE]        = "RUN_RAD_IDLE"
    };
    if ((unsigned)code >= sizeof(names) / sizeof(names[0]) || names[code] == NULL)
    {
        return "UNKNOWN";
    }
    return names[code];
}

const char *ChassisLed_AlertName(chassis_led_alert_t alert)
{
    static const char *const names[] = {
        [CHASSIS_LED_ALERT_NONE]            = "NONE",
        [CHASSIS_LED_ALERT_CAL_ERR]         = "CAL_ERR",
        [CHASSIS_LED_ALERT_WHEEL_HOT]       = "W_HOT",
        [CHASSIS_LED_ALERT_SHOOTER_OFFLINE] = "SHOOT_OFF",
        [CHASSIS_LED_ALERT_GIMBAL_CRIT]     = "GIMB_CRIT",
        [CHASSIS_LED_ALERT_WHEEL_OFFLINE]   = "W_OFF",
        [CHASSIS_LED_ALERT_YAW]             = "YAW",
        [CHASSIS_LED_ALERT_PITCH_CAN2]      = "PITCH_CAN2",
        [CHASSIS_LED_ALERT_RADAR_FAULT]     = "RADAR"
    };
    if ((unsigned)alert >= sizeof(names) / sizeof(names[0]) || names[alert] == NULL)
    {
        return "UNKNOWN";
    }
    return names[alert];
}
