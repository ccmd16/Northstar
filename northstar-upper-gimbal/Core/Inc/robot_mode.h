#ifndef STM32_PLAY_ROBOT_MODE_H
#define STM32_PLAY_ROBOT_MODE_H

#include "rc_dbus.h"

/*右上为安全档；左下右中仅转摩擦轮，左下右下再转拨弹盘，均保留手动底盘与手动云台*/
typedef enum {
    ROBOT_MODE_SAFE         = 0U,
    ROBOT_MODE_NORMAL       = 1U,
    ROBOT_MODE_SPINTOP      = 2U,
    ROBOT_MODE_RADAR_DRIVE  = 3U, /*旧固件模式码，保留含义，不再由遥控器选择*/
    ROBOT_MODE_NORMAL_TRACK = 5U,
    ROBOT_MODE_RADAR_TRACK  = 6U, /*旧固件模式码，保留含义，不再由遥控器选择*/
    ROBOT_MODE_TRACK_FIRE   = 7U,
    ROBOT_MODE_MANUAL_FEED  = 8U,
    ROBOT_MODE_MANUAL_FRIC  = 9U,
} robot_mode_t;

static inline robot_mode_t robot_mode_decode(const rc_dbus_state_t *rc)
{
    if (rc == NULL || !rc->online) {
        return ROBOT_MODE_SAFE;
    }
    uint8_t sw_left  = rc->switch_position[RC_DBUS_SW_LEFT_INDEX];
    uint8_t sw_right = rc->switch_position[RC_DBUS_SW_RIGHT_INDEX];

    if (sw_right != RC_DBUS_SW_MID && sw_right != RC_DBUS_SW_DOWN) {
        return ROBOT_MODE_SAFE;
    }
    switch (sw_left) {
    case RC_DBUS_SW_UP:
        return sw_right == RC_DBUS_SW_MID ? ROBOT_MODE_NORMAL : ROBOT_MODE_SPINTOP;
    case RC_DBUS_SW_MID:
        return sw_right == RC_DBUS_SW_MID ? ROBOT_MODE_NORMAL_TRACK : ROBOT_MODE_TRACK_FIRE;
    case RC_DBUS_SW_DOWN:
        return sw_right == RC_DBUS_SW_MID ? ROBOT_MODE_MANUAL_FRIC : ROBOT_MODE_MANUAL_FEED;
    default:
        return ROBOT_MODE_SAFE;
    }
}

static inline const char *robot_mode_name(robot_mode_t m)
{
    switch (m) {
    case ROBOT_MODE_SAFE:         return "SAFE";
    case ROBOT_MODE_NORMAL:       return "NORMAL";
    case ROBOT_MODE_SPINTOP:      return "SPINTOP";
    case ROBOT_MODE_RADAR_DRIVE:  return "RADAR_DRIVE";
    case ROBOT_MODE_NORMAL_TRACK: return "NORMAL_TRACK";
    case ROBOT_MODE_RADAR_TRACK:  return "RADAR_TRACK";
    case ROBOT_MODE_TRACK_FIRE:   return "TRACK_FIRE";
    case ROBOT_MODE_MANUAL_FEED:  return "MANUAL_FEED";
    case ROBOT_MODE_MANUAL_FRIC:  return "MANUAL_FRIC";
    default:                      return "SAFE";
    }
}

static inline int robot_mode_is_manual_chassis(robot_mode_t m)
{
    return m == ROBOT_MODE_NORMAL ||
           m == ROBOT_MODE_SPINTOP ||
           m == ROBOT_MODE_NORMAL_TRACK ||
           m == ROBOT_MODE_TRACK_FIRE ||
           m == ROBOT_MODE_MANUAL_FEED ||
           m == ROBOT_MODE_MANUAL_FRIC;
}

static inline int robot_mode_is_spintop(robot_mode_t m)
{
    return m == ROBOT_MODE_SPINTOP;
}

static inline int robot_mode_is_friction(robot_mode_t m)
{
    return m == ROBOT_MODE_TRACK_FIRE ||
           m == ROBOT_MODE_MANUAL_FRIC ||
           m == ROBOT_MODE_MANUAL_FEED;
}

static inline int robot_mode_is_fire(robot_mode_t m)
{
    return m == ROBOT_MODE_TRACK_FIRE || m == ROBOT_MODE_MANUAL_FEED;
}

static inline int robot_mode_is_radar(robot_mode_t m)
{
    return m == ROBOT_MODE_RADAR_DRIVE;
}

static inline int robot_mode_is_track(robot_mode_t m)
{
    return m == ROBOT_MODE_NORMAL_TRACK ||
           m == ROBOT_MODE_TRACK_FIRE;
}

extern volatile robot_mode_t g_robot_mode;

#endif /* STM32_PLAY_ROBOT_MODE_H */
