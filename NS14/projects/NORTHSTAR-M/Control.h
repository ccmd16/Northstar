#pragma once
#include <stdbool.h>
#include <stdint.h>

enum Mode { Observe, Axis, Support, Preview, Balance };
enum Phase { Idle, Check, Ready, Second, Enabling, Ramp, Run, Locked };
enum Fault { None, Stop, RemoteLost, PermitLost, BusError, Timing, Sensor, Stale,
             Driver, Hot, Pose, Travel, Speed, Overload, TimeLimit, Invalid, TxError };

typedef struct {
    int feedback, output;
    float limit, measuredMax, speedMax, temperature;
} AxisCfg;

typedef struct {
    float zero, scale, min, max, hold, tolerance, bias, kp, kd;
} HipCfg;

typedef struct {
    int mode, axis, activeHips, map[3], forward, turn;
    float pulse, duration, ramp, saturation, maxPitch, maxRoll, armTilt, trim;
    float radius, wheelNmPerAmp[2], gain[4], maxSpeed, maxYaw, accel, yawGain, maxError;
    int rcMs, wheelMs, hipMs;
    AxisCfg motor[6];
    HipCfg hip[4];
} Profile;

typedef struct {
    float pos, speed, load;
    uint32_t tick;
    int state, temp, rotor;
    bool valid;
} Motor;

typedef struct {
    uint32_t tick;
    int a, b, lq;
    uint32_t linkTick;
    float drive, turn;
    bool valid;
} Radio;

typedef struct {
    uint8_t bytes[64], count;
    uint32_t last;
} Crsf;

typedef struct {
    uint32_t now;
    float dt, pitch, roll, rate, yaw;
    bool key, permit, busOk, imuOk;
    Radio rc;
    Motor motor[6];
} Sample;

typedef struct {
    int phase, fault, keyState, next, misses;
    float held, elapsed, armTime, saturated, velocity, error, demand[6], out[6], start[4];
    bool live;
} Control;

typedef struct {
    uint16_t id;
    uint8_t data[8];
} Frame;

bool MotorRead(Motor *m, int i, const uint8_t *d, uint32_t now);
int RadioFeed(Crsf *c, Radio *r, uint8_t byte, uint32_t now);
void ControlStep(Control *s, const Profile *p, const Sample *in);
void ControlStop(Control *s, int reason);
int ControlFrames(Control *s, const Profile *p, Frame frames[5]);
