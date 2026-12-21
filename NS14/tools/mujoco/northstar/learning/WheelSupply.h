/* 仅供离线仿真使用，所有功率以瓦计，储能以焦耳计。 */
#ifndef NORTHSTAR_WHEEL_SUPPLY_H
#define NORTHSTAR_WHEEL_SUPPLY_H

#include <mujoco/mujoco.h>

typedef struct {
    double k[6];
    double ratio, torquePerAmp, voltage, sourceW, extraA, chargeA, capacityJ, energyJ, efficiency, driveCurve;
    double steps, requestW, outputW, drawW, peakRequestW, peakOutputW, peakDrawW, peakSourceW, peakShaftW, peakHipW;
    double outputJ, sourceJ, drawJ, chargeJ, lackJ, lowJ, hipJ, hipSq, wheelSq, peakHipNm, peakWheelNm;
    double aboveMs, shortMs, curveMs, idleMs, excessJ, peakFreeW, initialJ;
    double motorSq[6];
} WsMeter;

int WsSize(void);
void WsApply(WsMeter *meter, mjData *data);

#endif
