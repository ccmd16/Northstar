/* MuJoCo-only adapter. Inputs are measured from the simulated Northstar chassis. */
#include "WheelLegCore.h"

#if defined(_WIN32)
#define SIM_EXPORT __declspec(dllexport)
#else
#define SIM_EXPORT
#endif

typedef struct {
    WheelLegCorePid length[2], pitch_trim;
    fp32 speed_ref, distance_error, yaw_ref, length_ref;
} CourseState;

SIM_EXPORT unsigned int course_state_bytes(void) { return (unsigned int)sizeof(CourseState); }

SIM_EXPORT void course_reset(CourseState *s, fp32 dt, fp32 heading)
{
    s->speed_ref = s->distance_error = 0.0f;
    s->yaw_ref = heading;
    s->length_ref = .18f;
    WheelLegCorePidConfigure(&s->pitch_trim, 0, 200.0f*dt, 0, 30, 30);
    WheelLegCorePidClear(&s->pitch_trim);
    for (int side = 0; side < 2; side++) {
        WheelLegCorePidConfigure(&s->length[side], .7f, dt, 0, .065f, .030f);
        WheelLegCorePidClear(&s->length[side]);
    }
}

/* Sagittal hub-to-hip lengths from closing the three Northstar CAD loops
 * at differential motor angles of 0, 0.2, ..., 1.4 rad. */
static fp32 opening_for_length(fp32 length)
{
    static const fp32 lengths[] = {.14000f, .16331f, .18958f, .21811f,
                                    .24804f, .27848f, .30861f, .33768f};
    length = WheelLegCoreClamp(length, lengths[0], lengths[7]);
    int index = 0;
    while (index < 6 && length > lengths[index + 1]) {
        index++;
    }
    return .2f*(index + (length-lengths[index])/(lengths[index+1]-lengths[index]));
}

/* obs: tilt about axle, tilt rate, forward velocity, heading, heading rate,
 * start-up support fraction, four hip positions, four velocities, chassis
 * pitch and rate, and left/right hip-to-hub lengths in the chassis plane. */
SIM_EXPORT void course_step(CourseState *s, fp32 dt, fp32 speed, fp32 turn, fp32 length,
                            const fp32 *obs, fp32 *out)
{
    static const fp32 gain[WHEELLEG_CORE_LQR_ROW_COUNT] =
        {44, 5.0f, 1.4f, 5.8f, 0, 0, 0, 0, 0, -26.0f, 320.0f, 18.0f};
    s->speed_ref = WheelLegCoreSlewFp32(s->speed_ref, speed, 1.4f * dt);
    fp32 error = obs[2] - s->speed_ref;
    s->distance_error = WheelLegCoreClamp(s->distance_error + dt * error, -.22f, .22f);
    fp32 wheel = WheelLegCoreLqrWheelOutput(gain, obs[0], obs[1], s->distance_error,
                                            error, 0.0f, 0.0f);
    s->yaw_ref = obs[3] + WheelLegCoreClamp(WheelLegCoreWrapPi(s->yaw_ref + dt*turn - obs[3]), -.4f, .4f);
    fp32 steering = WheelLegCoreTurnTorque(s->yaw_ref, obs[3], obs[4] - turn, 1.1f, .55f, 1.0f);
    out[0] = WheelLegCoreClamp(wheel - steering, -5.0f, 5.0f);
    out[1] = WheelLegCoreClamp(wheel + steering, -5.0f, 5.0f);
    const fp32 trim = WheelLegCorePidCalc(&s->pitch_trim, 0, obs[14]);
    const fp32 swing = WheelLegCoreLqrHipOutput(gain, obs[0], obs[1], s->distance_error,
                                               error, obs[14], obs[15], trim);
    s->length_ref = WheelLegCoreSlewFp32(s->length_ref, length, .13f*dt);
    for (int side = 0; side < 2; side++) {
        fp32 correction = WheelLegCorePidCalc(&s->length[side], obs[16+side], s->length_ref);
        fp32 half_opening = .5f * opening_for_length(s->length_ref + correction);
        for (int joint = 0; joint < 2; joint++) {
            int i = 2*side + joint;
            fp32 target = .20f + (joint ? half_opening : -half_opening);
            fp32 support = (joint ? 14.0f : -12.0f) * obs[5];
            fp32 torque = support + 65.0f*(target-obs[6+i]) - 2.0f*obs[10+i] + .5f*swing;
            out[2+i] = WheelLegCoreClamp(torque, -24.0f, 24.0f);
        }
    }
    out[6] = s->length_ref;
}
