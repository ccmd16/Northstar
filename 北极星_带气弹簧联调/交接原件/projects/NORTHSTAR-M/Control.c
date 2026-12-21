#include "Control.h"
#include <math.h>
#include <string.h>

static float clip(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

static int word(const uint8_t *d)
{
    return d[0] * 256 + d[1];
}

bool MotorRead(Motor *m, int i, const uint8_t *d, uint32_t now)
{
    if (i < 0 || i > 5) return false;
    if (i < 2) {
        if (word(d) > 8191) return false;
        m->pos = (float)word(d);
        m->speed = (int16_t)word(d + 2) * (0.104719755f * 17.f / 268.f);
        m->load = (int16_t)word(d + 4) * (20.f / 16384.f);
        m->temp = d[6];
    } else {
        if ((d[0] & 15) != i + 1) return false;
        m->state = d[0] >> 4;
        m->pos = word(d + 1) * (25.f / 65535.f) - 12.5f;
        m->speed = (word(d + 3) >> 4) * (90.f / 4095.f) - 45.f;
        m->load = (word(d + 4) & 4095) * (108.f / 4095.f) - 54.f;
        m->temp = d[6];
        m->rotor = d[7];
    }
    m->tick = now;
    m->valid = true;
    return true;
}

/* 仅接收 ELRS 的标准 CRSF 通道和链路统计，其他帧不得刷新控制时效。 */
int RadioFeed(Crsf *c, Radio *r, uint8_t byte, uint32_t now)
{
    if (now - c->last > 3) c->count = 0;
    c->last = now;
    uint8_t *d = c->bytes;
    if (c->count == 0 && byte != 0xc8) return 0;
    d[c->count++] = byte;
    if (c->count < 2) return 0;
    int length = d[1];
    if (length < 2 || length > 62) {
        c->count = 0;
        r->valid = false;
        return -1;
    }
    if (c->count < length + 2) return 0;
    c->count = 0;
    uint8_t crc = 0;
    for (int j = 2; j < length+1; ++j) {
        crc ^= d[j];
        for (int k = 0; k < 8; ++k) crc = (uint8_t)((crc << 1) ^ ((crc & 128) ? 0xd5 : 0));
    }
    if (crc != byte) {
        r->valid = false;
        return -1;
    }
    if (d[2] == 0x14) {
        r->lq = length == 12 && d[5] <= 100 ? d[5] : 0;
        r->linkTick = now;
        return r->lq ? 0 : -1;
    }
    if (d[2] != 0x16) return 0;
    r->valid = false;
    if (length != 24) return -1;
    int ch[6] = {0};
    for (int i = 0; i < 6; ++i) {
        if (i == 2 || i == 3) continue;
        int j = 3 + 11*i/8;
        ch[i] = ((d[j] | (d[j+1] << 8) | (d[j+2] << 16)) >> (11*i % 8)) & 2047;
        if (ch[i] < 172 || ch[i] > 1811) return -1;
    }
    r->a = ch[4] > 1550 ? 1 : ch[4] < 430 ? 2 : 3;
    r->b = ch[5] > 1550 ? 1 : ch[5] < 430 ? 2 : 3;
    r->drive = (ch[1] - 992) / 820.f;
    r->turn = (ch[0] - 992) / 820.f;
    if (fabsf(r->drive) < .05f) r->drive = 0;
    if (fabsf(r->turn) < .05f) r->turn = 0;
    r->tick = now;
    r->valid = true;
    return 1;
}

static bool used(const Profile *p, int i)
{
    if (p->mode == Axis) return i == p->axis;
    return i < 2 ? p->mode != Support : p->activeHips;
}

static bool hips(const Profile *p)
{
    return p->mode == Axis ? p->axis >= 2 : p->activeHips;
}

static float angle(const Profile *p, const Sample *u, int i)
{
    const HipCfg *h = &p->hip[i-2];
    return (u->motor[i].pos - h->zero) * h->scale * p->motor[i].feedback;
}

void ControlStop(Control *s, int reason)
{
    if (s->phase != Locked) s->fault = reason;
    s->phase = Locked;
    s->velocity = s->error = 0;
    memset(s->out, 0, sizeof s->out);
}

static int check(const Profile *p, const Sample *u, int phase)
{
    if (!u->busOk) return BusError;
    if (!u->permit) return PermitLost;
    if (!u->rc.valid || u->now - u->rc.tick > (uint32_t)p->rcMs ||
        u->rc.lq <= 0 || u->now - u->rc.linkTick > 500) return RemoteLost;
    if (!u->imuOk || !isfinite(u->roll) || !isfinite(u->pitch) ||
        !isfinite(u->rate) || !isfinite(u->yaw)) return Sensor;
    if (fabsf(u->pitch - p->trim) >= p->maxPitch || fabsf(u->roll) >= p->maxRoll) return Pose;
    if (phase <= Enabling && (fabsf(u->pitch - p->trim) > p->armTilt ||
        fabsf(u->roll) > p->armTilt || fabsf(u->rate) > .15f || fabsf(u->yaw) > .15f)) return Pose;
    for (int i = 0; i < 6; ++i) {
        const Motor *m = &u->motor[i];
        if (!used(p, i)) {
            if (i >= 2 && m->valid && m->state != 0) return Driver;
            continue;
        }
        const AxisCfg *a = &p->motor[i];
        uint32_t age = u->now - m->tick;
        if (!m->valid || age > (uint32_t)(i < 2 ? p->wheelMs : p->hipMs)) return Stale;
        if (!isfinite(m->pos) || !isfinite(m->speed) || !isfinite(m->load)) return Invalid;
        if (m->temp >= a->temperature || m->rotor >= a->temperature) return Hot;
        if (fabsf(m->load) >= a->measuredMax) return Overload;
        if (fabsf(m->speed) >= a->speedMax || (phase <= Enabling && fabsf(m->speed) > .2f)) return Speed;
        if (i < 2) continue;
        if (m->state > 1 || ((phase < Enabling || p->mode == Preview) && m->state) ||
            (phase > Enabling && p->mode != Preview && m->state != 1)) return Driver;
        const HipCfg *h = &p->hip[i-2];
        float q = angle(p,u,i);
        if (q <= h->min || q >= h->max || (p->mode != Axis && fabsf(q - h->hold) >= h->tolerance)) return Travel;
    }
    return None;
}

static void calculate(Control *s, const Profile *p, const Sample *u)
{
    bool saturated = false;
    float ramp = fminf(s->elapsed / p->ramp, 1);
    float req[6] = {0};
    if (p->mode == Axis) {
        req[p->axis] = p->pulse * ramp;
    } else {
        for (int i = 2; i < 6 && hips(p); ++i) {
            const HipCfg *h = &p->hip[i-2];
            float target = s->start[i-2] + ramp * (h->hold - s->start[i-2]);
            float speed = u->motor[i].speed * p->motor[i].feedback * h->scale;
            // 力矩按虚功折算到电机输出轴。符号在限幅后统一处理。
            req[i] = h->scale * (ramp * h->bias + h->kp * (target - angle(p,u,i)) - h->kd * speed);
        }
        if (p->mode != Support && s->phase == Run) {
            float w = 0;
            for (int i = 0; i < 2; ++i) w += .5f * u->motor[i].speed * p->motor[i].feedback;
            float v = (w + u->rate) * p->radius;
            s->velocity += clip(u->rc.drive * p->forward * p->maxSpeed - s->velocity, u->dt * p->accel);
            s->error += (v - s->velocity) * u->dt;
            if (fabsf(s->error) >= p->maxError) {
                ControlStop(s, Travel);
                return;
            }
            const float *k = p->gain;
            float torque = -(k[0] * s->error + k[1] * (v - s->velocity) +
                             k[2] * (u->pitch - p->trim) + k[3] * u->rate);
            float yaw = p->yawGain * (u->rc.turn * p->turn * p->maxYaw - u->yaw);
            req[0] = (torque - yaw) / p->wheelNmPerAmp[0];
            req[1] = (torque + yaw) / p->wheelNmPerAmp[1];
        }
    }
    for (int i = 0; i < 6; ++i) {
        if (!used(p, i)) continue;
        const AxisCfg *m = &p->motor[i];
        if (!isfinite(req[i])) {
            ControlStop(s, Invalid);
            return;
        }
        saturated |= fabsf(req[i]) >= m->limit;
        s->demand[i] = req[i] * m->output;
        s->out[i] = clip(s->demand[i], m->limit);
    }
    s->saturated = saturated ? s->saturated + u->dt : 0;
    if (s->saturated >= p->saturation) ControlStop(s, Overload);
}

void ControlStep(Control *s, const Profile *p, const Sample *u)
{
    if (s->phase == Locked) return;
    if (p->mode < Observe || p->mode > Balance) {
        ControlStop(s, Invalid);
        return;
    }
    if (s->phase == Idle) {
        // 开机按住不算授权。先松开，再按住一秒后松开。
        if (!u->key) {
            if (s->keyState == 2) {
                s->phase = Check;
                s->fault = None;
            }
            s->keyState = 1;
            s->held = 0;
        } else if (s->keyState && (s->held += u->dt) >= 1.f) s->keyState = 2;
        return;
    }
    if (u->key) {
        ControlStop(s, Stop);
        return;
    }
    if (!u->busOk) {
        ControlStop(s, BusError);
        return;
    }
    if (p->mode == Observe) return;
    if (!(u->dt >= .002f && u->dt <= .004f)) {
        ControlStop(s, Timing);
        return;
    }
    int why = check(p, u, s->phase);
    bool neutral = !u->rc.drive && !u->rc.turn;
    int a = u->rc.a, b = u->rc.b;
    if (s->phase == Check) {
        s->fault = why;
        s->held = (!why && neutral && a == 2 && b == 2) ? s->held + u->dt : 0;
        if (s->held >= 1) {
            s->phase = Ready;
            s->held = 0;
        }
        return;
    }
    if (why) {
        ControlStop(s, why);
        return;
    }
    if (s->phase < Run && !neutral) {
        ControlStop(s, Stop);
        return;
    }
    if (s->phase == Ready || s->phase == Second) {
        s->armTime += u->dt;
        if (s->armTime >= 8) {
            ControlStop(s, TimeLimit);
            return;
        }
        if (s->phase == Ready) {
            if (b != 2) {
                ControlStop(s, Stop);
                return;
            }
            if (a == 1) s->phase = Second;
            return;
        }
        if (a != 1) {
            ControlStop(s, Stop);
            return;
        }
        if (b != 1) return;
        for (int i = 2; i < 6; ++i) s->start[i-2] = angle(p,u,i);
        s->live = p->mode != Preview;
        s->phase = hips(p) && s->live ? Enabling : Ramp;
        s->held = 0;
        return;
    }
    if (a != 1 || b != 1) {
        ControlStop(s, Stop);
        return;
    }
    if (s->phase == Enabling) {
        s->held += u->dt;
        if (s->held > .03f) {
            ControlStop(s, Driver);
            return;
        }
        for (int i = 2; i < 6; ++i) {
            if (used(p,i) && u->motor[i].state != 1) return;
        }
        s->phase = Ramp;
    }
    s->elapsed += u->dt;
    if (s->elapsed >= p->duration) {
        ControlStop(s, TimeLimit);
        return;
    }
    if (s->phase == Ramp && s->elapsed >= p->ramp) {
        if (p->mode != Axis && p->mode != Support &&
            (fabsf(u->pitch - p->trim) > p->armTilt || fabsf(u->rate) > .15f)) {
                ControlStop(s, Pose);
                return;
            }
        s->phase = Run;
    }
    if ((p->mode == Axis || p->mode == Support) && !neutral) {
        ControlStop(s, Stop);
        return;
    }
    calculate(s, p, u);
}

static void request(Frame *f, int i)
{
    f->id = 0x7ff;
    f->data[0] = (uint8_t)(i + 1);
    f->data[2] = 0xcc;
}

int ControlFrames(Control *s, const Profile *p, Frame frames[5])
{
    int n = 0;
    memset(frames, 0, 5 * sizeof(*frames));
    if (s->phase == Idle) return 0;
    if (!s->live) {
        if (s->phase == Locked || !hips(p)) return 0;
        if (p->mode == Observe) {
            request(frames, 2 + s->next);
            s->next = (s->next + 1) % 4;
            return 1;
        }
        for (int i = 2; i < 6; ++i) {
            if (used(p,i)) request(&frames[n++], i);
        }
        return n;
    }
    if (p->mode == Observe || p->mode == Preview) return 0;
    bool stop = s->phase == Locked;
    if (used(p,0) || used(p,1)) {
        Frame *f = &frames[n++];
        f->id = 0x200;
        for (int i = 0; i < 2; ++i) {
            int value = stop ? 0 : (int)(s->out[i] * 819.2f);
            f->data[2*i] = (uint8_t)((uint16_t)value >> 8);
            f->data[2*i+1] = (uint8_t)value;
        }
    }
    for (int i = 2; i < 6; ++i) {
        if (!used(p,i)) continue;
        Frame *f = &frames[n++];
        f->id = (uint16_t)(i + 1);
        if (stop || s->phase == Enabling) {
            if (!stop && s->held > 0) {
                request(f,i);
                continue;
            }
            memset(f->data, 255, 7);
            f->data[7] = stop ? 0xfd : 0xfc;
        } else {
            // MIT 的位置、速度增益均为零，保持力矩由主控计算。
            int t = (int)((s->out[i] + 54) * (4095.f / 108.f) + .5f);
            f->data[0] = 0x80;
            f->data[2] = 0x80;
            f->data[6] = (uint8_t)(t >> 8);
            f->data[7] = (uint8_t)t;
        }
    }
    if (stop && ++s->misses >= 3) s->live = false;
    return n;
}
