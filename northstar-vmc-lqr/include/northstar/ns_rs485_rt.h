#ifndef NORTHSTAR_NS_RS485_RT_H_
#define NORTHSTAR_NS_RS485_RT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Dual-MC02 Real-Time RS485 Protocol (USART2, 921600 8N1, half-duplex, 500 Hz)
 * Shared byte-for-byte between Lower MC02 (Master) and Upper MC02 (Slave).
 *
 * Wire format:
 *   [0] = 0x5A, [1] = 0x4E ("ZN" / Northstar RT), [2] = frame_type
 *   ... little-endian payload ...
 *   [N-2..N-1] = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, little-endian)
 */

#define NS_RS485_SOF0            0x5AU
#define NS_RS485_SOF1            0x4EU
#define NS_RS485_TYPE_MASTER     0x01U
#define NS_RS485_TYPE_SLAVE      0x02U
#define NS_RS485_MASTER_SIZE     32U
#define NS_RS485_SLAVE_SIZE      36U
#define NS_RS485_MAX_FRAME_SIZE  36U
#define NS_RS485_LINK_TIMEOUT_MS 100U

/* Robot mode numbers match Falcon_sentry robot_mode_t and 0x82 Vision protocol */
typedef enum {
    NS_RMODE_SAFE         = 0U,
    NS_RMODE_NORMAL       = 1U,
    NS_RMODE_SPINTOP      = 2U,
    NS_RMODE_RADAR_DRIVE  = 3U,
    NS_RMODE_NORMAL_TRACK = 5U,
    NS_RMODE_TRACK_FIRE   = 7U,
    NS_RMODE_MANUAL_FEED  = 8U,
    NS_RMODE_MANUAL_FRIC  = 9U
} ns_robot_mode_t;

/* Master -> Slave flags */
#define NS_MFLAG_GIMBAL_ALLOW    (1U << 0)
#define NS_MFLAG_HARD_ESTOP      (1U << 1)
#define NS_MFLAG_CHASSIS_BALANCE (1U << 2)
#define NS_MFLAG_YAW_RUNNING     (1U << 3)
#define NS_MFLAG_YAW_ONLINE      (1U << 4)
#define NS_MFLAG_RC_FRESH        (1U << 5)
#define NS_MFLAG_CHASSIS_STILL   (1U << 6)

/* Master -> Slave feeder_flags */
#define NS_FFLAG_ONLINE          (1U << 0)
#define NS_FFLAG_FEEDING         (1U << 1)
#define NS_FFLAG_STALL           (1U << 2)

/* Slave -> Master upper_flags */
#define NS_UFLAG_IMU_VALID       (1U << 0)
#define NS_UFLAG_PITCH_RUNNING   (1U << 1)
#define NS_UFLAG_FRIC_READY      (1U << 2)
#define NS_UFLAG_VIS_TRACKING    (1U << 3)
#define NS_UFLAG_VIS_ONLINE      (1U << 4)
#define NS_UFLAG_UPPER_ESTOP     (1U << 5)
#define NS_UFLAG_CRUISE_SHIFT    6U
#define NS_UFLAG_CRUISE_MASK     (3U << NS_UFLAG_CRUISE_SHIFT)

/* Slave -> Master upper_faults */
#define NS_UFAULT_IMU_MAG        (1U << 0)
#define NS_UFAULT_IMU_OFFLINE    (1U << 1)
#define NS_UFAULT_PITCH_OFFLINE  (1U << 2)
#define NS_UFAULT_FRIC_OFFLINE   (1U << 3)
#define NS_UFAULT_CAN1_BUSOFF    (1U << 4)

typedef enum {
    NS_YAW_CMD_DISABLE      = 0U,
    NS_YAW_CMD_WORLD_MANUAL = 1U,
    NS_YAW_CMD_WORLD_TRACK  = 2U,
    NS_YAW_CMD_WORLD_CRUISE = 3U,
    NS_YAW_CMD_WORLD_HOLD   = 4U
} ns_yaw_cmd_mode_t;

typedef struct {
    uint8_t  seq;
    uint8_t  robot_mode;
    uint8_t  flags;
    int16_t  rc_pitch_stick;     /* -660..+660 (positive = pitch up) */
    int16_t  rc_yaw_stick;       /* -660..+660 (Falcon_sentry convention: positive stick = CW / -yaw) */
    float    yaw_rel_rad;        /* Lower Yaw relative angle [-pi, pi], CCW+ */
    float    yaw_motor_vel_rads; /* Lower Yaw shaft velocity (rad/s) */
    float    chassis_omega_rads; /* Lower chassis yaw angular velocity (rad/s, CCW+) */
    uint32_t lower_time_ms;
    int16_t  feeder_rpm;
    uint8_t  feeder_flags;
    uint8_t  yaw_state;          /* high nibble: phase (0..2), low nibble: DM motor_state */
} ns_rs485_master_msg_t;

typedef struct {
    uint8_t  echo_seq;
    uint8_t  upper_flags;
    uint8_t  yaw_cmd_mode;       /* ns_yaw_cmd_mode_t */
    float    head_yaw_rad;       /* Head HI14R3 calibrated world yaw [-pi, pi], CCW+ */
    float    head_yaw_rate_rads; /* Head HI14R3 calibrated world yaw rate (rad/s, CCW+) */
    float    yaw_target_rad;     /* Target world yaw (rad, CCW+) */
    float    yaw_vel_ff_rads;    /* Velocity feedforward (rad/s, CCW+) */
    float    yaw_acc_ff_rads2;   /* Acceleration feedforward (rad/s^2, CCW+) */
    float    pitch_enc_rad;      /* Pitch encoder angle (rad, up+) */
    int16_t  fric_rpm_avg;       /* Average friction wheel speed magnitude (RPM) */
    uint8_t  upper_faults;
    uint8_t  reserved;
} ns_rs485_slave_msg_t;

typedef struct {
    uint8_t  buf[NS_RS485_MAX_FRAME_SIZE];
    uint8_t  len;
    uint32_t last_byte_ms;
    uint32_t rx_ok_count;
    uint32_t rx_crc_err;
    uint32_t rx_bad_frame;
} ns_rs485_parser_t;

typedef struct {
    ns_robot_mode_t mode;
    int16_t         pitch_stick; /* -660..+660 */
    int16_t         yaw_stick;   /* -660..+660 */
    bool            gimbal_allow;
} ns_crsf_gimbal_cmd_t;

uint16_t ns_rs485_crc16(const uint8_t *data, size_t len);

void ns_rs485_encode_master(const ns_rs485_master_msg_t *msg,
                            uint8_t out[NS_RS485_MASTER_SIZE]);
bool ns_rs485_decode_master(const uint8_t in[NS_RS485_MASTER_SIZE],
                            ns_rs485_master_msg_t *out);

void ns_rs485_encode_slave(const ns_rs485_slave_msg_t *msg,
                           uint8_t out[NS_RS485_SLAVE_SIZE]);
bool ns_rs485_decode_slave(const uint8_t in[NS_RS485_SLAVE_SIZE],
                           ns_rs485_slave_msg_t *out);

void ns_rs485_parser_init(ns_rs485_parser_t *p);

/* Feed one byte into stream parser; returns NS_RS485_TYPE_MASTER or NS_RS485_TYPE_SLAVE
 * when a CRC-valid frame completes, or 0 otherwise. */
uint8_t ns_rs485_parser_feed(ns_rs485_parser_t *p,
                             uint8_t byte,
                             uint32_t now_ms,
                             ns_rs485_master_msg_t *out_master,
                             ns_rs485_slave_msg_t *out_slave);

/* Decode ELRS CRSF CH3 (pitch), CH4 (yaw), CH6 (vision/track), CH10 (shooter)
 * while preserving all existing Northstar chassis channels. */
void ns_crsf_decode_gimbal(const uint16_t ch[16],
                           bool rc_fresh,
                           bool armed_ch11,
                           bool hard_estop,
                           bool spin_top_enable,
                           bool *fire_low_seen,
                           ns_crsf_gimbal_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_RS485_RT_H_ */
