/* SPDX-License-Identifier: Apache-2.0
 * 北极星离线仿真。每个副本独占控制状态和 mjData，模型和地面索引共享只读。
 * 复用驾驶端控制和学习接口，避免在 Python 里逐毫秒切换线程。
 */
#include <mujoco/mujoco.h>
#include "../../learning/WbrLearningBridge.c"
#include "WheelSupply.h"

typedef struct {
    OwnWbrState core;
    const unsigned char *ground;
    int base;
    int wheel[2];
    int sensor[28];
    float out[40];
    float pushExtension;
    float pullTorque;
    float pushTorque;
} NsState;

int NsSize(void)
{
    return sizeof(NsState);
}

/* 等价于 WbrGasSpring.gas_generalized_force。两个安装点各施一个反向力。
 * 仅在独立实验进程安装，不能缓存另一台车的安装点编号。 */
void NsSpring(const mjModel *m, mjData *d)
{
#ifdef __clang__
    /* 对齐 NumPy 的逐项平方求和，避免微小舍入差异在长接触过程中放大。 */
#pragma clang fp contract(off)
#endif
    const char *sites[] = {"left_gas_upper", "left_gas_lower", "right_gas_upper", "right_gas_lower"};
    const mjtNum zero[3] = {0};
    mjtNum qfrc[m->nv];
    memset(qfrc, 0, sizeof(qfrc));
    for (int i = 0; i < 4; i += 2) {
        const int a = mj_name2id(m, mjOBJ_SITE, sites[i]);
        const int b = mj_name2id(m, mjOBJ_SITE, sites[i+1]);
        if (a < 0 || b < 0) {
            return;
        }
        const mjtNum *p = d->site_xpos + 3*a;
        const mjtNum *q = d->site_xpos + 3*b;
        mjtNum plus[3], minus[3], length2 = 0;
        for (int j = 0; j < 3; j++) {
            plus[j] = q[j] - p[j];
            length2 += plus[j]*plus[j];
        }
        const mjtNum length = sqrt(length2);
        for (int j = 0; j < 3; j++) {
            plus[j] = NS_SPRING_N * plus[j] / length;
            minus[j] = -plus[j];
        }
        mj_applyFT(m, d, minus, zero, p, m->site_bodyid[a], qfrc);
        mj_applyFT(m, d, plus, zero, q, m->site_bodyid[b], qfrc);
    }
    for (int j = 0; j < m->nv; j++) {
        d->qfrc_passive[j] += qfrc[j];
    }
}

int NsInit(NsState *s, const mjModel *m, const float *config,
           const int *indices, const unsigned char *ground, float length)
{
    memset(s, 0, sizeof(*s));
    OwnWbrState *core = OwnWbrCreate(config);
    if (!core) {
        return 0;
    }
    s->core = *core;
    OwnWbrDestroy(core);
    core = &s->core;
    s->ground = ground;
    s->base = mj_name2id(m, mjOBJ_BODY, "base_link");
    s->wheel[0] = mj_name2id(m, mjOBJ_BODY, "lwlink");
    s->wheel[1] = mj_name2id(m, mjOBJ_BODY, "rwlink");
    memcpy(s->sensor, indices, sizeof(s->sensor));
    return m->nu == 6 && s->base >= 0 && s->wheel[0] >= 0 && s->wheel[1] >= 0 &&
        OwnWbrSetClimbFold(core, 1) && OwnWbrSetJointLimits(core, 20, 40) &&
        OwnWbrSetStage(core, 3) && OwnWbrSetLegLength(core, length) &&
        OwnWbrEnableRise(core, 0) && OwnWbrSetGasSpring(core, NS_SPRING_N) &&
        OwnWbrSetJumpProfile(core, 2) && OwnWbrSetStepJump(core, 0) &&
        OwnWbrSetStepClimb(core, 2) && OwnWbrSetDriveMode(core, 1);
}

/* 与驾驶端 wheel_loads 和 wheel_climb_resistance 使用相同的投影与轮轴带宽。 */
static void NsContacts(NsState *s, const mjModel *m, const mjData *d)
{
    const mjtNum *r = d->xmat + 9*s->base;
    const double norm = fmax(hypot(r[0], r[3]), 1e-8);
    double load[2] = {0}, drag[2] = {0};
    for (int i = 0; i < d->ncon; i++) {
        const mjContact *c = d->contact + i;
        const int a = c->geom[0], b = c->geom[1];
        if (a < 0 || b < 0 || !(s->ground[a] || s->ground[b])) {
            continue;
        }
        const int body = m->geom_bodyid[s->ground[a] ? b : a];
        const int side = body == s->wheel[0] ? 0 : 1;
        if (body != s->wheel[side]) {
            continue;
        }
        mjtNum wrench[6];
        mj_contactForce(m, d, i, wrench);
        const double z = fabs(c->frame[2]);
        if (z >= 0.5) {
            load[side] += z*fabs(wrench[0]);
        } else if (z <= 0.35 && c->pos[2] >= d->xpos[3*body+2] - 0.25*s->core.radius) {
            const double projection = (s->ground[a] ? -1 : 1) *
                (c->frame[0]*r[0] + c->frame[1]*r[3]) / norm;
            drag[side] += fmax(0, projection)*fmax(0, wrench[0]);
        }
    }
    OwnWbrSetWheelLoads(&s->core, load[0], load[1]);
    OwnWbrSetClimbResistance(&s->core, drag[0], drag[1]);
}

/* 只调节速度参考的斜率，不改目标速度、转向或控制器的松键与换向状态机。 */
static void NsRamp(OwnWbrState *core, float speed, float action)
{
    if (action == 0 || core->step_climb_phase || core->reverse_brake ||
        speed*core->last_drive_command < 0 || core->drive_release_settle_left > 0) {
        return;
    }
    const float step = (speed == 0 ? 2.0f : 1.0f)*0.003f;
    const float error = speed - core->v_ref;
    const float adjusted = step * expf(1.2f * action);
    if (fabsf(error) > adjusted || fabsf(error) > step) {
        core->v_ref += copysignf(1, error) * (fminf(fabsf(error), adjusted) - step);
    }
}

/* 每次触台只决策一次。力矩增量仅作用于回滚和前推，不延续到收轮轨迹。 */
void NsSchedule(NsState *s, float offset, float extension, float pull, float push)
{
    s->core.climb_retract_reach += offset;
    s->pushExtension = extension;
    s->pullTorque = pull;
    s->pushTorque = push;
}

static void NsApproach(NsState *s)
{
    if (s->core.step_climb_phase != 1 || s->core.step_climb_elapsed != 0) {
        return;
    }
    /* 原控制从开始前推计时，距离与时间任一达到即收轮。只在开始后修正一次计时。 */
    const int pushing = s->core.climb_push_at > 0;
    if (pushing && s->pushExtension != 0) {
        s->core.climb_push_at += s->pushExtension;
        s->pushExtension = 0;
    }
    const float increment = pushing ? s->pushTorque : s->pullTorque;
    if (increment != 0) {
        s->out[2] = WheelLegCoreClamp(s->out[2]-increment, -5.2f, 5.2f);
        s->out[5] = WheelLegCoreClamp(s->out[5]+increment, -5.2f, 5.2f);
    }
}

static int NsIntegrate(const mjModel *m, mjData *d, WsMeter *meter, int steps, int checkBase)
{
    /* 同一控制周期内轮矩请求不变，供电按瞬时转速重算。不要反复缩小上一步的结果。 */
    const double left = d->ctrl[2], right = d->ctrl[5];
    for (int i = 0; i < steps; i++) {
        if (meter) {
            d->ctrl[2] = left;
            d->ctrl[5] = right;
            WsApply(meter, d);
        }
        mj_step(m, d);
        mj_forward(m, d);
        if (checkBase >= 0 && d->xmat[9*checkBase+8] < 0.5) {
            return 60;
        }
    }
    return 0;
}

/* u 依次为行驶速度、偏航角速度、测试扰动力、斜率动作、髋和轮的对称动作。
 * 返回的观测和评分数据分开使用，策略不能读取真实位置或外力。 */
int NsAdvance(NsState *s, const mjModel *m, mjData *d, const float *u,
              int ticks, int stopOnContact, float *out, WsMeter *meter)
{
    const float command[3] = {u[0], u[1], 0};
    const float delta[6] = {0, u[4], u[5], 0, u[4], u[5]};
    d->xfrc_applied[6*s->base] = u[2];
    float peakTilt = 0, peakTorque = 0;
    double hip2 = 0, wheel2 = 0;
    const double wheelStart = meter ? meter->wheelSq : 0.;
    for (int t = 0; t < ticks; t++) {
        float sensor[28];
        for (int j = 0; j < 28; j++) {
            sensor[j] = d->sensordata[s->sensor[j]];
        }
        NsContacts(s, m, d);
        NsRamp(&s->core, command[0], u[3]);
        const int rc = WbrLearningStep(&s->core, sensor, command, delta, s->out);
        if (rc) {
            return rc;
        }
        NsApproach(s);
        peakTilt = fmaxf(peakTilt, fmaxf(fabsf(s->out[6]), fabsf(s->out[7])));
        if (peakTilt > 1.04719755f) {
            return 60;
        }
        const float hipLimit = fminf(40, s->out[31]);
        for (int i = 0; i < 6; i++) {
            const float value = s->out[i];
            if (i%3 == 2) {
                d->ctrl[i] = value;
                wheel2 += value*value;
            } else {
                d->ctrl[i] = WheelLegCoreClamp(value, -hipLimit, hipLimit);
                peakTorque = fmaxf(peakTorque, fabs(d->ctrl[i]));
                hip2 += d->ctrl[i]*d->ctrl[i];
            }
        }
        NsIntegrate(m, d, meter, 3, -1);
        if (stopOnContact && s->core.step_climb_phase) {
            ticks = t+1;
            break;
        }
    }
    if (d->warning[mjWARN_BADQPOS].number || d->warning[mjWARN_BADQVEL].number ||
        d->warning[mjWARN_BADQACC].number) {
        return 61;
    }
    memcpy(out, s->out, sizeof(s->out));
    out[40] = d->sensordata[s->sensor[5]];
    out[41] = d->sensordata[s->sensor[6]];
    out[42] = s->core.step_climb_phase;
    out[43] = s->core.climb_retract_reach;
    out[44] = s->core.wheel_load_n[0];
    out[45] = s->core.wheel_load_n[1];
    out[46] = s->core.climb_resistance_n[0] + s->core.climb_resistance_n[1];
    out[47] = peakTilt;
    out[48] = hip2 / (4*ticks);
    out[49] = meter ? (meter->wheelSq-wheelStart)/(6*ticks) : wheel2/(2*ticks);
    out[50] = peakTorque;
    const mjtNum *r = d->xmat + 9*s->base;
    out[51] = (r[0]*d->qvel[0] + r[3]*d->qvel[1]) / fmax(1e-8, hypot(r[0], r[3]));
    return 0;
}

/* 独立平衡试验。接管后不调用原控制器，策略每 12 毫秒独立给出六路力矩。
 * 模型中的气弹簧仍是机械被动力，不叠加原来的电机补偿。 */
int NsDirect(const NsState *s, const mjModel *m, mjData *d, const float *u, float push, WsMeter *meter)
{
    d->xfrc_applied[6*s->base] = push;
    for (int i = 0; i < 6; i++) {
        if (!isfinite(u[i]) || fabsf(u[i]) > 1) {
            return 6;
        }
        d->ctrl[i] = u[i]*(i%3 == 2 ? 5.2 : s->core.joint_continuous);
    }
    if (NsIntegrate(m, d, meter, 12, s->base)) {
        return 60;
    }
    return d->warning[mjWARN_BADQPOS].number || d->warning[mjWARN_BADQVEL].number ||
        d->warning[mjWARN_BADQACC].number ? 61 : 0;
}
