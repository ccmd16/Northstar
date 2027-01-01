#ifndef NORTHSTAR_NS_BMI_PITCH_H_
#define NORTHSTAR_NS_BMI_PITCH_H_

#include <stdbool.h>
#include <math.h>

/* 已通过加速度模长和转速检查后调用。沿前后方向加减速时模长仍可接近 1g，
 * 因此在轮上平衡时不把小角速度当成静止。起立、髋保持和预览沿用原校准速度。 */
static inline double BmiPitchCorrection(bool balancing, bool quiet, double error,
                                        double dt, double *bias)
{
    if (quiet && (!balancing || fabs(error) < 0.010)) {
        *bias += 0.02 * error * dt;
        if (*bias >  0.015) *bias =  0.015;
        if (*bias < -0.015) *bias = -0.015;
    }
    return (balancing ? 0.30 : (quiet ? 1.50 : 0.50)) * error;
}

#endif
