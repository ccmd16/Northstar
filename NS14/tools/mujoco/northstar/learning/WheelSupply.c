/* 轮端供电试验。执行器与供电分开，两只轮子共用一份上游功率和一份储能。 */
#include "WheelSupply.h"
#include <math.h>

int WsSize(void)
{
    return sizeof(WsMeter);
}

static double WsEstimate(const WsMeter *s, double torque, double velocity)
{
    /* 与 WbrMotorTelemetry 的六项估算相同。不把制动时的负值当作能回收的电。 */
    const double i = torque / s->torquePerAmp;
    const double w = velocity * s->ratio;
    const double *k = s->k;
    return fmax(0., k[0] + k[1]*i + k[2]*fabs(w) + k[3]*i*w + k[4]*i*i + k[5]*w*w);
}

static double WsEnvelope(const WsMeter *s, double torque, double velocity)
{
    /* 单独的电压敏感性对照。按 M3508 手册中配 C620 的三个工作点插值，转速轴随电压缩放。
     * 不改变默认模型，也不在逆向制动时强制施加驱动方向的速度边界。 */
    if (!s->driveCurve || torque*velocity < 0.) {
        return torque;
    }
    const double rpm = fabs(velocity)*60./(2.*mjPI) * (24./s->voltage);
    const double bound = rpm < 469. ? 4.5 - 1.5*rpm/469. : fmax(0., 3.*(482.-rpm)/13.);
    return copysign(fmin(fabs(torque), bound), torque);
}

static void WsShare(WsMeter *s, double available, double u[2], const double w[2])
{
    /* 已经减小母线负荷的制动分量保持原值。只在耗电分量上找共同倍率，
     * 避免一侧制动、一侧驱动时把两侧都削弱。 */
    double base[2], delta[2];
    for (int i = 0; i < 2; i++) {
        base[i] = WsEstimate(s, u[i], w[i]) <= WsEstimate(s, 0., w[i]) ? u[i] : 0.;
        delta[i] = u[i] - base[i];
    }
    double lo = 0., hi = 1.;
    for (int n = 0; n < 28; n++) {
        const double mid = (lo + hi)/2.;
        const double p = WsEstimate(s, base[0]+mid*delta[0], w[0])
                       + WsEstimate(s, base[1]+mid*delta[1], w[1]);
        if (p <= available) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    for (int i = 0; i < 2; i++) {
        u[i] = base[i] + lo*delta[i];
    }
}

void WsApply(WsMeter *s, mjData *d)
{
    /* 北极星每个物理步 1 毫秒。供电台账在物理步积分，不随策略更新而重置。 */
    const double dt = .001;
    const double w[2] = {d->actuator_velocity[2], d->actuator_velocity[5]};
    double u[2] = {d->ctrl[2], d->ctrl[5]};
    s->steps++;
    s->requestW = WsEstimate(s, u[0], w[0]) + WsEstimate(s, u[1], w[1]);
    s->peakRequestW = fmax(s->peakRequestW, s->requestW);
    u[0] = WsEnvelope(s, u[0], w[0]);
    u[1] = WsEnvelope(s, u[1], w[1]);
    s->curveMs += u[0] != d->ctrl[2] || u[1] != d->ctrl[5];
    const double need = WsEstimate(s, u[0], w[0]) + WsEstimate(s, u[1], w[1]);
    s->peakFreeW = fmax(s->peakFreeW, need);
    s->aboveMs += need > s->sourceW;
    s->excessJ += fmax(0., need - s->sourceW)*dt;
    const double burst = fmin(s->extraA*s->voltage, s->energyJ*s->efficiency/dt);
    const double available = s->sourceW + burst;
    if (need > available) {
        WsShare(s, available, u, w);
        s->shortMs++;
    }
    d->ctrl[2] = u[0];
    d->ctrl[5] = u[1];
    s->outputW = WsEstimate(s, u[0], w[0]) + WsEstimate(s, u[1], w[1]);
    /* 若仅空转损耗就超过供电，标记该点不满足模型假设，不能当作成功案例。 */
    s->idleMs += s->outputW > available + 1e-6;
    s->drawW = fmin(burst, fmax(0., s->outputW-s->sourceW));
    /* 按未削减的需求判断余量，避免把数值求解误差当成回充电力。 */
    const double spare = fmin(s->chargeA*s->voltage, fmax(0., s->sourceW-need));
    const double charge = fmin(spare, (s->capacityJ-s->energyJ)/(dt*s->efficiency));
    const double source = fmin(s->sourceW, s->outputW) + charge;
    s->energyJ += dt*(charge*s->efficiency - s->drawW/s->efficiency);
    s->energyJ = fmin(s->capacityJ, fmax(0., s->energyJ));
    s->lowJ = fmin(s->lowJ, s->energyJ);
    s->drawJ += s->drawW*dt;
    s->chargeJ += charge*dt;
    s->outputJ += s->outputW*dt;
    s->sourceJ += source*dt;
    s->lackJ += fmax(0., need - s->outputW)*dt;
    s->peakDrawW = fmax(s->peakDrawW, s->drawW);
    s->peakOutputW = fmax(s->peakOutputW, s->outputW);
    s->peakSourceW = fmax(s->peakSourceW, source);
    s->peakShaftW = fmax(s->peakShaftW, fmax(0., u[0]*w[0]) + fmax(0., u[1]*w[1]));
    s->wheelSq += u[0]*u[0] + u[1]*u[1];
    s->peakWheelNm = fmax(s->peakWheelNm, fmax(fabs(u[0]), fabs(u[1])));
    /* 髋只记负担，不从 240 瓦中扣除。机械正功与力矩平方均不等同于实测温度。 */
    double hip = 0.;
    for (int side = 0; side < 2; side++) {
        s->motorSq[side*3+2] += u[side]*u[side];
        for (int j = side*3; j < side*3+2; j++) {
            hip += fmax(0., d->ctrl[j]*d->actuator_velocity[j]);
            s->peakHipNm = fmax(s->peakHipNm, fabs(d->ctrl[j]));
            s->hipSq += d->ctrl[j]*d->ctrl[j];
            s->motorSq[j] += d->ctrl[j]*d->ctrl[j];
        }
    }
    s->hipJ += hip*dt;
    s->peakHipW = fmax(s->peakHipW, hip);
}
