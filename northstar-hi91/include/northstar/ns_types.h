#ifndef NORTHSTAR_NS_TYPES_H_
#define NORTHSTAR_NS_TYPES_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NS_ACTUATOR_COUNT 6U
#define NS_CAN_MAX_DLC    8U
#define NS_PI             3.14159265358979323846
#define NS_RAD_TO_DEG     (180.0 / NS_PI)
#define NS_DEG_TO_RAD     (NS_PI / 180.0)

/* Explicit nullable floating-point and integer fields (preserves JSON null). */
typedef struct {
    bool   has_value;
    double value;
} ns_optional_f64_t;

typedef struct {
    bool    has_value;
    int32_t value;
} ns_optional_i32_t;

typedef struct {
    bool   has_value;
    double min_rad;
    double max_rad;
} ns_optional_bounds_t;

typedef enum {
    NS_CH_W1 = 0, /* 左轮 M3508/C620: 1 -> 0x201 */
    NS_CH_W2 = 1, /* 右轮 M3508/C620: 2 -> 0x202 */
    NS_CH_J3 = 2, /* 左前 J8009-2EC:  3 -> 0x013 */
    NS_CH_J4 = 3, /* 左后 J8009-2EC:  4 -> 0x014 */
    NS_CH_J5 = 4, /* 右前 J8009-2EC:  5 -> 0x015 */
    NS_CH_J6 = 5, /* 右后 J8009-2EC:  6 -> 0x016 */
    NS_CH_UNKNOWN = 255
} ns_channel_id_t;

typedef enum {
    NS_PROTO_DJI_C620   = 1,
    NS_PROTO_DAMIAO_MIT = 2
} ns_protocol_kind_t;

/* Raw classic/FD CAN frame envelope passed into the read-only parser. */
typedef struct {
    uint64_t timestamp_us;
    uint32_t can_id;
    uint8_t  dlc;
    bool     is_extended;
    bool     is_rtr;
    bool     is_fd;
    uint8_t  data[NS_CAN_MAX_DLC];
} ns_can_frame_t;

/* Parse outcome classification (strict bad-frame rejection). */
typedef enum {
    NS_PARSE_OK                = 0,
    NS_PARSE_ERR_NULL_ARG      = 1,
    NS_PARSE_ERR_EXTENDED_ID   = 2,
    NS_PARSE_ERR_RTR_FRAME     = 3,
    NS_PARSE_ERR_FD_FRAME      = 4,
    NS_PARSE_ERR_UNKNOWN_ID    = 5,
    NS_PARSE_ERR_BAD_DLC       = 6,
    NS_PARSE_ERR_ID_MISMATCH   = 7,
    NS_PARSE_ERR_INVALID_STATE = 8,
    NS_PARSE_ERR_VALUE_RANGE   = 9,
    NS_PARSE_ERR_TEMP_RANGE    = 10
} ns_parse_status_t;

/* Decoded frame payload kind. */
typedef enum {
    NS_FRAME_NONE              = 0,
    NS_FRAME_C620_STATE        = 1,
    NS_FRAME_DM_STATE          = 2,
    NS_FRAME_DM_PARAM_REPLY    = 3,
    NS_FRAME_DM_PARAM_SAVE_ACK = 4
} ns_frame_kind_t;

/* Damiao J8009-2EC status / fault nibble (D[0] >> 4), per manual V1.1 & V1.4. */
typedef enum {
    NS_DM_STATE_DISABLED             = 0x0,
    NS_DM_STATE_ENABLED              = 0x1,
    NS_DM_ERR_OUTPUT_SHAFT_CALIB     = 0x3,
    NS_DM_ERR_SENSOR_OUTPUT          = 0x4,
    NS_DM_ERR_MOTOR_ENCODER_CALIB    = 0x5,
    NS_DM_ERR_OVERVOLTAGE            = 0x8,
    NS_DM_ERR_UNDERVOLTAGE           = 0x9,
    NS_DM_ERR_OVERCURRENT            = 0xA,
    NS_DM_ERR_MOS_OVERTEMP           = 0xB,
    NS_DM_ERR_COIL_OVERTEMP          = 0xC,
    NS_DM_ERR_COMM_LOST              = 0xD,
    NS_DM_ERR_OVERLOAD               = 0xE
} ns_damiao_state_t;

/* Per-frame / per-channel quality warning & fault flags. */
enum {
    NS_QF_NONE                 = 0U,
    NS_QF_RESERVED_NONZERO     = (1U << 0), /* C620 DATA[7] != 0 */
    NS_QF_OVERTEMP_WARN        = (1U << 1), /* C620 >= 125C or DM >= 100C */
    NS_QF_ACTUATOR_FAULT       = (1U << 2), /* DM ERR >= 0x3 */
    NS_QF_UNEXPECTED_ENABLED   = (1U << 3), /* DM ERR == 0x1 during passive stage */
    NS_QF_NON_MONOTONIC_TIME   = (1U << 4), /* Frame timestamp < previous */
    NS_QF_AGE_WARN             = (1U << 5), /* Frame age in warning band */
    NS_QF_AGE_STALE            = (1U << 6), /* Frame age exceeded stale limit */
    NS_QF_POLL_CANCELLED       = (1U << 7), /* Recorded poll timeout / cancel event */
    NS_QF_RECENT_BAD_FRAME     = (1U << 8)  /* Last frame on this ID was malformed */
};

typedef enum {
    NS_TIMELINESS_NEVER_SEEN = 0,
    NS_TIMELINESS_FRESH      = 1,
    NS_TIMELINESS_WARN       = 2,
    NS_TIMELINESS_STALE      = 3
} ns_timeliness_t;

typedef enum {
    NS_QUALITY_UNSEEN   = 0,
    NS_QUALITY_GOOD     = 1,
    NS_QUALITY_DEGRADED = 2,
    NS_QUALITY_STALE    = 3,
    NS_QUALITY_FAULT    = 4
} ns_quality_level_t;

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_TYPES_H_ */
