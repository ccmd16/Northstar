#include "northstar/ns_tf_log.h"
#include "northstar/ns_vmc_lqr.h"

#include <string.h>

static void ns_tf_barrier(void) {
#if defined(__GNUC__) || defined(__clang__)
    __asm volatile("" ::: "memory");
#endif
}

void ns_tf_ring_init(ns_tf_ring_t *r) {
    if (r == NULL) return;
    r->head = 0UL;
    r->tail = 0UL;
    r->pushed = 0UL;
    r->dropped = 0UL;
}

bool ns_tf_ring_push(ns_tf_ring_t *r, const ns_tf_sample_t *s) {
    uint32_t head, tail, next;
    if (r == NULL || s == NULL) return false;
    head = r->head;
    tail = r->tail;
    next = (head + 1UL) & (NS_TF_RING_CAP - 1U);
    if (next == tail) {
        r->dropped += 1UL;
        return false;
    }
    r->buf[head] = *s;
    ns_tf_barrier();
    r->head = next;
    r->pushed += 1UL;
    return true;
}

bool ns_tf_ring_pop(ns_tf_ring_t *r, ns_tf_sample_t *out) {
    const ns_tf_sample_t *s = TfPeek(r, 0U);
    if (s == NULL || out == NULL) return false;
    *out = *s;
    TfConsume(r, 1U);
    return true;
}

uint32_t ns_tf_ring_used(const ns_tf_ring_t *r) {
    uint32_t head, tail;
    if (r == NULL) return 0UL;
    head = r->head;
    tail = r->tail;
    return (head - tail) & (NS_TF_RING_CAP - 1U);
}

/* 前台写卡完成才释放这些行，写入期间中断不能覆盖它们。 */
const ns_tf_sample_t *TfPeek(const ns_tf_ring_t *r, uint32_t offset)
{
    if (offset >= ns_tf_ring_used(r)) return NULL;
    ns_tf_barrier();
    return &r->buf[(r->tail + offset) & (NS_TF_RING_CAP - 1U)];
}

void TfConsume(ns_tf_ring_t *r, uint32_t count)
{
    if (count == 0U || count > ns_tf_ring_used(r)) return;
    ns_tf_barrier();
    r->tail = (r->tail + count) & (NS_TF_RING_CAP - 1U);
}

static uint8_t tfBcd(uint8_t v)
{
    if ((v & 15U) > 9U || (v >> 4) > 9U) return UINT8_MAX;
    return (uint8_t)((v >> 4) * 10U + (v & 15U));
}

bool TfDecodeTime(const uint8_t regs[9], ns_tf_time_t *out)
{
    static const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    ns_tf_time_t t = {0};
    if (out == NULL) return false;
    *out = t;
    /* 与 ARBATOS 的 MC02 约定一致，停振、低压及世纪位异常都不能当作实时时间。 */
    if (regs == NULL || (regs[0] & 0x20U) || (regs[2] & 0x80U) ||
        (regs[7] & 0x80U) || (regs[6] & 7U) > 6U) return false;
    t.year = tfBcd(regs[8]);
    t.month = tfBcd(regs[7] & 0x1FU);
    t.day = tfBcd(regs[5] & 0x3FU);
    t.hour = tfBcd(regs[4] & 0x3FU);
    t.minute = tfBcd(regs[3] & 0x7FU);
    t.second = tfBcd(regs[2] & 0x7FU);
    if (t.year < 20U || t.year > 99U || t.month < 1U || t.month > 12U ||
        t.hour > 23U || t.minute > 59U || t.second > 59U || t.day < 1U ||
        t.day > days[t.month - 1U] + (t.month == 2U && t.year % 4U == 0U)) return false;
    t.valid = 1U;
    *out = t;
    return true;
}

TfClockCode TfCheckClock(const uint8_t regs[9], ns_tf_time_t *out)
{
    if (TfDecodeTime(regs, out)) return TF_RTC_OK;
    if (regs == NULL) return TF_RTC_IO;
    if (regs[0] & 0x20U) return TF_RTC_STOP;
    if (regs[2] & 0x80U) return TF_RTC_LOW;
    return TF_RTC_CALENDAR;
}

uint32_t TfFatTime(const ns_tf_time_t *rtc)
{
    if (rtc == NULL || !rtc->valid) return (1UL << 21) | (1UL << 16); /* 1980-01-01 */
    return ((uint32_t)(rtc->year + 20U) << 25) | ((uint32_t)rtc->month << 21) |
           ((uint32_t)rtc->day << 16) | ((uint32_t)rtc->hour << 11) |
           ((uint32_t)rtc->minute << 5) | (rtc->second >> 1);
}

bool TfUpdateStop(ns_tf_stop_t *stop, uint8_t prev, uint8_t mode, uint16_t lock,
                  const ns_tf_rc_t *rc, uint32_t now_ms)
{
    bool running = prev == NS_VMC_MODE_BALANCE || prev == NS_VMC_MODE_STAND_UP;
    bool fault = mode == NS_VMC_MODE_FAULT_LATCHED && prev != mode;
    if (!fault && !((running || prev == NS_VMC_MODE_HIP_HOLD) && mode == NS_VMC_MODE_PREVIEW) &&
        !(running && mode == NS_VMC_MODE_HIP_HOLD)) return false;
    stop->ms = now_ms;
    stop->count++;
    stop->from = prev;
    stop->to = mode;
    stop->lock = lock;
    if (fault) stop->reason = TF_STOP_FAULT;
    else if (rc->estop & 1U) stop->reason = TF_STOP_PA15;
    else if (rc->estop & 2U) stop->reason = TF_STOP_UART;
    else if (!rc->seen) stop->reason = TF_STOP_NO_RC;
    else if (!rc->ok && now_ms - rc->ch_ms > 150U) stop->reason = TF_STOP_CH_TIMEOUT;
    else if (!rc->ok && rc->link_seen && !rc->link[2]) stop->reason = TF_STOP_LQ_ZERO;
    else if (!rc->ok && rc->link_seen) stop->reason = TF_STOP_LINK_TIMEOUT;
    else if (!rc->arm) stop->reason = TF_STOP_CH11;
    else if (!rc->engage) stop->reason = TF_STOP_CH5;
    else if (prev == NS_VMC_MODE_STAND_UP) stop->reason = TF_STOP_STAND_TIMEOUT;
    else stop->reason = TF_STOP_OTHER;
    return true;
}

void TfPowerSample(ns_tf_power_t *power, uint16_t raw)
{
    uint16_t mv = (uint16_t)(((uint32_t)raw * 36300UL + 32767UL) / 65535UL);
    if (!power->count || mv < power->min_mv) power->min_mv = mv;
    if (!power->count || mv > power->max_mv) power->max_mv = mv;
    power->mv = mv;
    if (power->count != UINT16_MAX) power->count++;
}

void TfWheelSample(ns_tf_wheel_t *wheel, int16_t raw)
{
    int32_t prev = wheel->peak;
    int32_t next = raw;
    if ((next < 0 ? -next : next) > (prev < 0 ? -prev : prev)) wheel->peak = raw;
    if (wheel->frames != UINT8_MAX) wheel->frames++;
}

int32_t TfCurrentMa(int16_t raw)
{
    return ((int32_t)raw * 20000 + (raw >= 0 ? 8192 : -8192)) / 16384;
}

typedef struct {
    char  *dst;
    size_t cap;
    size_t len;
    bool   overflow;
} ns_fmt_t;

static void fmt_ch(ns_fmt_t *f, char c) {
    if (f->len + 1U < f->cap) {
        f->dst[f->len++] = c;
    } else {
        f->overflow = true;
    }
}

static void fmt_str(ns_fmt_t *f, const char *s) {
    while (*s != '\0') {
        fmt_ch(f, *s++);
    }
}

static void fmt_u32(ns_fmt_t *f, uint32_t v) {
    char tmp[12];
    int n = 0;
    if (v == 0UL) {
        fmt_ch(f, '0');
        return;
    }
    while (v > 0UL && n < 12) {
        tmp[n++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (n > 0) {
        fmt_ch(f, tmp[--n]);
    }
}

static void fmt_i32(ns_fmt_t *f, int32_t v) {
    uint32_t u;
    if (v < 0) {
        fmt_ch(f, '-');
        u = (uint32_t)(-(v + 1)) + 1UL;
    } else {
        u = (uint32_t)v;
    }
    fmt_u32(f, u);
}

static void fmt_fixed3(ns_fmt_t *f, int32_t milli) {
    uint32_t u;
    uint32_t frac;
    if (milli < 0) {
        fmt_ch(f, '-');
        u = (uint32_t)(-(milli + 1)) + 1UL;
    } else {
        u = (uint32_t)milli;
    }
    fmt_u32(f, u / 1000UL);
    fmt_ch(f, '.');
    frac = u % 1000UL;
    fmt_ch(f, (char)('0' + (frac / 100UL)));
    fmt_ch(f, (char)('0' + ((frac / 10UL) % 10UL)));
    fmt_ch(f, (char)('0' + (frac % 10UL)));
}

static void fmt_fixed1(ns_fmt_t *f, int32_t tenths) {
    uint32_t u;
    if (tenths < 0) {
        fmt_ch(f, '-');
        u = (uint32_t)(-(tenths + 1)) + 1UL;
    } else {
        u = (uint32_t)tenths;
    }
    fmt_u32(f, u / 10UL);
    fmt_ch(f, '.');
    fmt_ch(f, (char)('0' + (u % 10UL)));
}

static void tfUnsigned(ns_fmt_t *f, uint32_t n)
{
    fmt_ch(f, ',');
    fmt_u32(f, n);
}

static void tfSigned(ns_fmt_t *f, int32_t n)
{
    fmt_ch(f, ',');
    fmt_i32(f, n);
}

static void tfPair(ns_fmt_t *f, uint8_t v)
{
    fmt_ch(f, (char)('0' + (v / 10U) % 10U));
    fmt_ch(f, (char)('0' + v % 10U));
}

static void tfAge(ns_fmt_t *f, uint8_t seen, uint32_t now, uint32_t last)
{
    if (seen) tfUnsigned(f, now - last);
    else tfSigned(f, -1);
}

size_t ns_tf_format_csv_header(char *buf, size_t cap) {
    static const char k_hdr[] =
        "t_ms,mode,bmi_valid,"
        "bmi_r_deg,bmi_p_deg,bmi_y_deg,"
        "bmi_wx_dps,bmi_wy_dps,bmi_wz_dps,"
        "bmi_ax_g,bmi_ay_g,bmi_az_g,"
        "hi_fresh,hi_frames,hi_sms,hi_rxms,hi_st,hi_crc_err,"
        "hi_r_deg,hi_p_deg,hi_y_deg,"
        "hi_gx_dps,hi_gy_dps,hi_gz_dps,"
        "hi_ax_g,hi_ay_g,hi_az_g,"
        "phi_err_deg,l_l_mm,l_r_mm,v_mms,"
        "rtc_valid,rtc_date,rtc_time,rc_ok,rc_fresh,rc_seen,rc_link_seen,"
        "rc_last_ch_ms,rc_age_ms,rc_wire_ms,rc_last_link_ms,rc_link_age_ms,rc_byte_ms,"
        "rc_frames,rc_link_frames,rc_bytes,rc_crc_err,rc_uart_err,rc_overflow,"
        "rc_rssi1_dbm,rc_rssi2_dbm,rc_lq,rc_snr_db,rc_antenna,rc_rf_mode,rc_tx_power_code,"
        "rc_dl_rssi_dbm,rc_dl_lq,rc_dl_snr_db,"
        "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,ch11,ch12,ch13,ch14,ch15,ch16,"
        "arm,engage,spin_cmd,boost,aux,ch11_ready,ch5_ready,spin_ready,s2_ready,estop,"
        "cmd_v_mms,cmd_strafe_mms,cmd_yaw_mrads,cmd_roll_mrad,cmd_leg_l_mm,cmd_leg_r_mm,"
        "v_ref_mms,pos_err_mm,theta_cdeg,com_trim_um,hold_permille,brake,hold,spin,spin_exit,"
        "wheel_l_ma,wheel_r_ma,cmd_l_ma,cmd_r_ma,peak_l_ma,peak_r_ma,rpm_l,rpm_r,"
        "wheel_l_age_ms,wheel_r_age_ms,wheel_l_fresh,wheel_r_fresh,fb_l_n,fb_r_n,temp_l_c,temp_r_c,"
        "vbat_mv,vbat_min_mv,vbat_max_mv,vbat_n,pwr5_en,lock_mask,stop_event,stop_count,"
        "stop_ms,stop_from,stop_to,stop_reason,stop_lock,reset_flags,tf_drop,"
        "rtc_status,rtc_boot,pos_fb_mm,hold_dv_mms,rot_l,rot_r,hip_age_ms,"
        "pitch_fb_mrads,leg_rel_mrads,leg_rate_mrads,tp_cmd_mnm,tp_fb_mnm,"
        "leg_gyro_mrads,ctrl_gap_ms,can_events,pitch_corr_urad\r\n";
    _Static_assert(sizeof(k_hdr) <= NS_TF_CSV_CAP, "TF CSV header too large");
    size_t len = sizeof(k_hdr) - 1U;
    if (buf == NULL || cap == 0U) return 0U;
    if (len >= cap) return 0U;
    memcpy(buf, k_hdr, len);
    buf[len] = '\0';
    return len;
}

size_t ns_tf_format_csv_row(const ns_tf_sample_t *s, char *buf, size_t cap) {
    ns_fmt_t f;
    size_t i;
    if (s == NULL || buf == NULL || cap == 0U) return 0U;
    f.dst = buf;
    f.cap = cap;
    f.len = 0U;
    f.overflow = false;

    fmt_u32(&f, s->t_ms); fmt_ch(&f, ',');
    fmt_u32(&f, (uint32_t)s->mode); fmt_ch(&f, ',');
    fmt_u32(&f, (uint32_t)s->bmi_valid);

    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, s->bmi_rpy_mdeg[i]); }
    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, s->bmi_gyro_mdps[i]); }
    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, (int32_t)s->bmi_acc_mg[i]); }

    fmt_ch(&f, ','); fmt_u32(&f, (uint32_t)s->hi_fresh);
    fmt_ch(&f, ','); fmt_u32(&f, s->hi_frames);
    fmt_ch(&f, ','); fmt_u32(&f, s->hi_sms);
    fmt_ch(&f, ','); fmt_u32(&f, s->hi_rxms);
    fmt_ch(&f, ','); fmt_u32(&f, (uint32_t)s->hi_status);
    fmt_ch(&f, ','); fmt_u32(&f, (uint32_t)s->hi_crc_err);

    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, s->hi_rpy_mdeg[i]); }
    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, s->hi_gyro_mdps[i]); }
    for (i = 0U; i < 3U; ++i) { fmt_ch(&f, ','); fmt_fixed3(&f, (int32_t)s->hi_acc_mg[i]); }

    fmt_ch(&f, ','); fmt_fixed1(&f, (int32_t)s->phi_err_d10);
    fmt_ch(&f, ','); fmt_i32(&f, (int32_t)s->l_l_mm);
    fmt_ch(&f, ','); fmt_i32(&f, (int32_t)s->l_r_mm);
    fmt_ch(&f, ','); fmt_i32(&f, (int32_t)s->v_mms);
    const ns_tf_rc_t *r = &s->rc;
    tfUnsigned(&f, s->rtc.valid);
    if (s->rtc.valid) {
        fmt_str(&f, ",20");
        tfPair(&f, s->rtc.year); tfPair(&f, s->rtc.month); tfPair(&f, s->rtc.day);
        fmt_ch(&f, ',');
        tfPair(&f, s->rtc.hour); tfPair(&f, s->rtc.minute); tfPair(&f, s->rtc.second);
    } else {
        fmt_str(&f, ",0,0");
    }
    tfUnsigned(&f, r->ok); tfUnsigned(&f, r->fresh);
    tfUnsigned(&f, r->seen); tfUnsigned(&f, r->link_seen);
    tfUnsigned(&f, r->ch_ms); tfAge(&f, r->seen, s->t_ms, r->ch_ms);
    tfUnsigned(&f, r->wire_ms);
    tfUnsigned(&f, r->link_ms); tfAge(&f, r->link_seen, s->t_ms, r->link_ms);
    tfUnsigned(&f, r->byte_ms);
    tfUnsigned(&f, r->frames); tfUnsigned(&f, r->link_frames);
    tfUnsigned(&f, r->bytes); tfUnsigned(&f, r->crc_err);
    tfUnsigned(&f, r->uart_err); tfUnsigned(&f, r->overflow);
    tfSigned(&f, -(int32_t)r->link[0]); tfSigned(&f, -(int32_t)r->link[1]);
    tfUnsigned(&f, r->link[2]); tfSigned(&f, (int8_t)r->link[3]);
    tfUnsigned(&f, r->link[4]); tfUnsigned(&f, r->link[5]); tfUnsigned(&f, r->link[6]);
    tfSigned(&f, -(int32_t)r->link[7]); tfUnsigned(&f, r->link[8]);
    tfSigned(&f, (int8_t)r->link[9]);
    for (i = 0; i < 16U; ++i) tfUnsigned(&f, r->ch[i]);
    tfUnsigned(&f, r->arm); tfUnsigned(&f, r->engage); tfUnsigned(&f, r->spin);
    tfUnsigned(&f, r->boost); tfUnsigned(&f, r->aux); tfUnsigned(&f, r->low_seen);
    tfUnsigned(&f, r->ch5_ready); tfUnsigned(&f, r->spin_ready);
    tfUnsigned(&f, r->s2_ready); tfUnsigned(&f, r->estop);
    tfSigned(&f, s->cmd_v); tfSigned(&f, s->cmd_strafe); tfSigned(&f, s->cmd_yaw);
    tfSigned(&f, s->cmd_roll); tfSigned(&f, s->cmd_leg_l); tfSigned(&f, s->cmd_leg_r);
    tfSigned(&f, s->v_ref); tfSigned(&f, s->pos_mm);
    tfSigned(&f, s->theta_cd); tfSigned(&f, s->com_um); tfSigned(&f, s->hold_permille);
    tfUnsigned(&f, s->brake); tfUnsigned(&f, s->hold);
    tfUnsigned(&f, s->spin); tfUnsigned(&f, s->spin_exit);
    for (i = 0; i < 2U; ++i) tfSigned(&f, TfCurrentMa(s->wheel[i].raw));
    for (i = 0; i < 2U; ++i) tfSigned(&f, TfCurrentMa(s->wheel[i].cmd));
    for (i = 0; i < 2U; ++i) tfSigned(&f, TfCurrentMa(s->wheel[i].peak));
    for (i = 0; i < 2U; ++i) tfSigned(&f, s->wheel[i].rpm);
    for (i = 0; i < 2U; ++i) tfUnsigned(&f, s->wheel[i].age_ms);
    for (i = 0; i < 2U; ++i) tfUnsigned(&f, s->wheel[i].fresh);
    for (i = 0; i < 2U; ++i) tfUnsigned(&f, s->wheel[i].frames);
    for (i = 0; i < 2U; ++i) tfSigned(&f, s->wheel[i].temp_c);
    tfUnsigned(&f, s->power.mv); tfUnsigned(&f, s->power.min_mv);
    tfUnsigned(&f, s->power.max_mv); tfUnsigned(&f, s->power.count);
    tfUnsigned(&f, s->power.en5); tfUnsigned(&f, s->lock);
    tfUnsigned(&f, s->stop_event); tfUnsigned(&f, s->stop.count);
    tfUnsigned(&f, s->stop.ms); tfUnsigned(&f, s->stop.from);
    tfUnsigned(&f, s->stop.to); tfUnsigned(&f, s->stop.reason);
    tfUnsigned(&f, s->stop.lock); tfUnsigned(&f, s->reset_flags); tfUnsigned(&f, s->dropped);
    tfUnsigned(&f, s->rtcStatus); tfUnsigned(&f, s->rtcBoot);
    tfSigned(&f, s->posFeedbackMm); tfSigned(&f, s->holdDvMms);
    tfUnsigned(&f, s->rotor[0]); tfUnsigned(&f, s->rotor[1]); tfUnsigned(&f, s->hipAgeMs);
    tfSigned(&f, s->pitchFb); tfSigned(&f, s->legRelative); tfSigned(&f, s->legRate);
    tfSigned(&f, s->tpCmd); tfSigned(&f, s->tpFeedback);
    tfSigned(&f, s->legGyro); tfUnsigned(&f, s->ctrlGapMs); tfUnsigned(&f, s->canEvents);
    tfSigned(&f, s->pitchCorrUrad);
    fmt_str(&f, "\r\n");

    if (f.overflow) {
        buf[0] = '\0';
        return 0U;
    }
    buf[f.len] = '\0';
    return f.len;
}
