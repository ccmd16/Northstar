#include "ns_sensors.h"
#include <math.h>
#include <string.h>

int ns_dbus_read(NsRc *rc,const uint8_t *p,size_t len,uint32_t now) {
    if (!rc) return 0;
    memset(rc,0,sizeof(*rc));
    if (!p || len!=18) return 0;
    /* Extract one 11-bit field at a time (right horizontal, right vertical,
       left horizontal, left vertical). UART framing/IDLE belongs to the port. */
    for (unsigned i=0;i<4;i++) {
        unsigned word=0;
        for (unsigned bit=0;bit<11;bit++) {
            unsigned k=11*i+bit;
            word|=((p[k/8]>>(k%8))&1u)<<bit;
        }
        if (word<324 || word>1724) return 0;
        rc->raw[i]=(int16_t)((int)word-1024);
    }
    for (unsigned i=0;i<2;i++) {
        rc->switches[i]=(p[5]>>(4+i*2))&3u;
        if (!rc->switches[i]) return 0;
    }
    if (p[12]>1 || p[13]>1) return 0;
    rc->time_us=now;
    rc->valid=1;
    return 1;
}

static float axis(int raw,int dead) {
    int a=raw>=0?raw:-raw;
    if (a<=dead) return 0;
    return copysignf((float)((a>660?660:a)-dead)/(660-dead),(float)raw);
}

void ns_rc_input(const NsRc *rc,const NsRcMap *map,uint32_t now,uint32_t permitted,NsInput *in) {
    if (!in) return;
    in->fresh_rc=0;in->mode=NS_STOP;
    in->velocity_cmd=0;in->yaw_cmd=0;
    if (!rc || !map || map->verified!=1 || rc->valid!=1 || map->right_switch>1 ||
        map->forward>=4 || map->yaw>=4 || map->yaw==map->forward || map->deadband>=660 ||
        map->forward_sign*map->forward_sign!=1 || map->yaw_sign*map->yaw_sign!=1 ||
        !isfinite(map->max_v) || !isfinite(map->max_yaw) || map->max_v<=0 || map->max_yaw<=0 ||
        !map->timeout_us || map->timeout_us>200000u || now-rc->time_us>map->timeout_us ||
        permitted>NS_BALANCE) return;
    unsigned sw=rc->switches[map->right_switch];
    if (sw!=1 && sw!=3) return;
    in->fresh_rc=1;
    /* Non-neutral commands in GPS remain visible to the neutral-start guard. */
    in->velocity_cmd=map->forward_sign*axis(rc->raw[map->forward],map->deadband)*map->max_v;
    in->yaw_cmd=map->yaw_sign*axis(rc->raw[map->yaw],map->deadband)*map->max_yaw;
    if (sw==3) in->mode=permitted;
}

static float dot3(const float *a,const float *b) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

int ns_attitude_input(const NsImuMap *m,const float q[4],const float omega[3],
                      uint32_t stamp,uint32_t now,NsInput *in) {
    if (!in) return 0;
    in->fresh_imu=0;
    if (!m || m->verified!=1 || !q || !omega || !m->timeout_us ||
        m->timeout_us>100000u || now-stamp>m->timeout_us) return 0;
    float n=q[0]*q[0]+dot3(q+1,q+1);
    if (!isfinite(n) || fabsf(n-1.f)>.015f) return 0;
    const float *a=m->body_from_sensor;
    for (unsigned i=0;i<3;i++) {
        for (unsigned j=0;j<=i;j++) {
            float r=dot3(a+i*3,a+j*3);
            if (!isfinite(r) || fabsf(r-(i==j?1.f:0.f))>.001f) return 0;
        }
    }
    float cross[]={a[1]*a[5]-a[2]*a[4],a[2]*a[3]-a[0]*a[5],a[0]*a[4]-a[1]*a[3]};
    if (dot3(cross,a+6)<.998f) return 0;
    float up[]={2.f*(q[1]*q[3]-q[0]*q[2])/n,2.f*(q[2]*q[3]+q[0]*q[1])/n,
                1.f-2.f*(q[1]*q[1]+q[2]*q[2])/n};
    float gy[3];
    for (unsigned i=0;i<3;i++) {
        gy[i]=omega[i]-m->gyro_bias[i];
        if (!isfinite(gy[i])) return 0;
    }
    float x=dot3(a,up),y=dot3(a+3,up),z=dot3(a+6,up);
    in->pitch=atan2f(-x,sqrtf(y*y+z*z));
    in->roll=atan2f(y,z);
    in->pitch_rate=dot3(a+3,gy);
    in->yaw_rate=dot3(a+6,gy);
    if (!isfinite(in->pitch_rate) || !isfinite(in->yaw_rate)) return 0;
    in->fresh_imu=1;
    return 1;
}
