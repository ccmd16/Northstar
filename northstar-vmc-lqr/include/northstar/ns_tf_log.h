#ifndef NORTHSTAR_NS_TF_LOG_H_
#define NORTHSTAR_NS_TF_LOG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NS_TF_RING_CAP 256U /* Power of 2: 2.56 s buffer @ 100 Hz */
#define NS_TF_CSV_CAP 1536U

typedef struct {
    uint8_t year, month, day, hour, minute, second; /* 年份相对 2000 年 */
    uint8_t valid;
} ns_tf_time_t;

typedef enum {
    TF_RTC_OK, TF_RTC_IO, TF_RTC_CALENDAR, TF_RTC_LOW, TF_RTC_STOP, TF_RTC_STALE
} TfClockCode;

typedef struct {
    uint32_t ch_ms, wire_ms, link_ms, byte_ms;
    uint32_t frames, link_frames, bytes, crc_err, uart_err, overflow;
    uint16_t ch[16];
    uint8_t link[10]; /* CRSF 0x14 的完整载荷 */
    uint8_t seen, link_seen, ok, fresh, arm, engage, spin, boost, aux;
    uint8_t low_seen, ch5_ready, spin_ready, s2_ready, estop;
} ns_tf_rc_t;

typedef enum {
    TF_STOP_NONE, TF_STOP_CH_TIMEOUT, TF_STOP_LQ_ZERO, TF_STOP_LINK_TIMEOUT,
    TF_STOP_CH11, TF_STOP_PA15, TF_STOP_UART, TF_STOP_CH5,
    TF_STOP_STAND_TIMEOUT, TF_STOP_FAULT, TF_STOP_NO_RC, TF_STOP_OTHER
} ns_tf_stop_reason_t;

typedef struct {
    uint32_t ms;
    uint16_t count, lock;
    uint8_t from, to, reason;
} ns_tf_stop_t;

typedef struct {
    uint16_t mv, min_mv, max_mv, count;
    uint8_t en5;
} ns_tf_power_t;

typedef struct {
    int16_t raw, cmd, peak, rpm;
    uint16_t age_ms;
    int16_t temp_c;
    uint8_t fresh, frames;
} ns_tf_wheel_t;

typedef struct {
    uint32_t t_ms;
    uint32_t hi_frames;
    uint32_t hi_sms;
    uint32_t hi_rxms;
    int32_t  bmi_rpy_mdeg[3];
    int32_t  bmi_gyro_mdps[3];
    int32_t  hi_rpy_mdeg[3];
    int32_t  hi_gyro_mdps[3];
    int16_t  bmi_acc_mg[3];
    int16_t  hi_acc_mg[3];
    int16_t  phi_err_d10;
    int16_t  l_l_mm;
    int16_t  l_r_mm;
    int16_t  v_mms;
    uint16_t hi_status;
    uint16_t hi_crc_err;
    uint8_t  mode;
    uint8_t  bmi_valid;
    uint8_t  hi_fresh;
    uint8_t  stop_event;
    ns_tf_time_t rtc;
    ns_tf_rc_t rc;
    ns_tf_stop_t stop;
    ns_tf_power_t power;
    ns_tf_wheel_t wheel[2];
    uint32_t dropped, reset_flags;
    uint16_t lock;
    int16_t cmd_v, cmd_strafe, cmd_yaw, cmd_roll, cmd_leg_l, cmd_leg_r;
    int16_t v_ref, pos_mm, theta_cd, com_um, hold_permille;
    uint8_t brake, hold, spin, spin_exit;
    uint8_t rtcStatus, rtcBoot;
    int16_t posFeedbackMm, holdDvMms;
    uint16_t rotor[2], hipAgeMs;
    int16_t pitchFb, legRelative, legRate, tpCmd, tpFeedback;
    int16_t legGyro;
    uint8_t ctrlGapMs, canEvents;
    int16_t pitchCorrUrad; /* 本采样间隔内，重力方向对机身 Y 轴的累计比例修正。 */
} ns_tf_sample_t;

typedef struct {
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t pushed;
    volatile uint32_t dropped;
    ns_tf_sample_t    buf[NS_TF_RING_CAP];
} ns_tf_ring_t;

void   ns_tf_ring_init(ns_tf_ring_t *r);
bool   ns_tf_ring_push(ns_tf_ring_t *r, const ns_tf_sample_t *s);
bool   ns_tf_ring_pop(ns_tf_ring_t *r, ns_tf_sample_t *out);
const ns_tf_sample_t *TfPeek(const ns_tf_ring_t *r, uint32_t offset);
void TfConsume(ns_tf_ring_t *r, uint32_t count);
uint32_t ns_tf_ring_used(const ns_tf_ring_t *r);

bool TfDecodeTime(const uint8_t regs[9], ns_tf_time_t *out);
TfClockCode TfCheckClock(const uint8_t regs[9], ns_tf_time_t *out);
uint32_t TfFatTime(const ns_tf_time_t *rtc);
bool TfUpdateStop(ns_tf_stop_t *stop, uint8_t prev, uint8_t mode, uint16_t lock,
                  const ns_tf_rc_t *rc, uint32_t now_ms);
void TfPowerSample(ns_tf_power_t *power, uint16_t raw);
void TfWheelSample(ns_tf_wheel_t *wheel, int16_t raw);
int32_t TfCurrentMa(int16_t raw);

size_t ns_tf_format_csv_header(char *buf, size_t cap);
size_t ns_tf_format_csv_row(const ns_tf_sample_t *s, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_NS_TF_LOG_H_ */
