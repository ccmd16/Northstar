#include "ns_can.h"
#include <string.h>
#include <math.h>

static const unsigned hip[4]={0,1,3,4}, wheel[2]={2,5};
static int good(float x) {return isfinite(x) && x>0.f && x<1.e5f;}
static int direction(int sign) {return sign==1 || sign==-1;}
static unsigned group(unsigned id) {return id<5?0x200:0x1ff;}

int ns_map_valid(const NsMap *m) {
    if (!m || !m->timeout_us || m->timeout_us>100000u ||
        m->ack_timeout_us<m->timeout_us || m->ack_timeout_us>1000000u) return 0;
    for (unsigned i=0;i<2;i++) {
        const NsWheelMap *w=m->wheel+i;
        if (!w->bus || !w->id || w->id>8 || !direction(w->sign) ||
            !good(w->gearbox) || !good(w->extra) || !good(w->efficiency) || w->efficiency>1 ||
            !good(w->gearbox_nm_per_a) || !good(w->limit_a) || w->limit_a>20) return 0;
        if (i && w->bus==m->wheel[0].bus && w->id==m->wheel[0].id) return 0;
    }
    for (unsigned i=0;i<4;i++) {
        const NsJointMap *j=m->joint+i;
        if (!j->bus || !j->tx || j->tx>15 || !j->rx || j->rx>=0x7ff ||
            j->rx==j->tx || !direction(j->sign) || !good(j->pmax) || !good(j->vmax) ||
            !good(j->tmax) || !good(j->ratio) || !good(j->efficiency) || j->efficiency>1 ||
            !isfinite(j->zero) || fabsf(j->zero)>j->pmax || !good(j->limit_nm) ||
            j->limit_nm>j->tmax*j->ratio*j->efficiency) return 0;
        for (unsigned k=0;k<i;k++) {
            const NsJointMap *p=m->joint+k;
            if (j->bus==p->bus && (j->tx==p->tx || j->rx==p->rx || j->rx==p->tx || j->tx==p->rx)) return 0;
        }
        for (unsigned k=0;k<2;k++) {
            const NsWheelMap *w=m->wheel+k;
            if (w->bus==j->bus && (j->rx==group(w->id) || j->rx==0x200u+w->id)) return 0;
        }
    }
    return 1;
}

static uint16_t u16(const uint8_t *p) {return (uint16_t)(((uint16_t)p[0]<<8)|p[1]);}
static int signed16(const uint8_t *p) {int a=u16(p); return a>32767?a-65536:a;}
static float dm_decode(unsigned v,float span,unsigned top) {return ((float)v*(2.f/top)-1.f)*span;}
static int bad(NsFeedback *f,unsigned bit) {f->malformed|=bit; return -1;}

int ns_receive(NsFeedback *f,const NsMap *m,const NsFrame *r,uint32_t now) {
    if (!f || !r || !ns_map_valid(m)) return -1;
    const uint8_t *p=r->data;
    for (unsigned i=0;i<6;i++) {
        int is_w=i==2 || i==5;
        const NsWheelMap *w=&m->wheel[i>=3];
        const NsJointMap *j=&m->joint[is_w?0:i-(i>=3)];
        if (r->bus!=(is_w?w->bus:j->bus) || r->id!=(is_w?0x200u+w->id:j->rx)) continue;
        unsigned bit=1u<<i;
        NsMotor *a=f->motor+i;
        if (r->dlc!=8 || ((f->seen&bit) && now-a->time_us>0x7fffffffu)) return bad(f,bit);
        if (is_w) {
            if (u16(p)>8191) return bad(f,bit);
            a->rotor_count=u16(p);
            a->rate=w->sign*signed16(p+2)*.10471975512f/(w->gearbox*w->extra);
            a->raw_current=(int16_t)signed16(p+4);  /* keep raw; no inferred feedback scale */
            a->temperature=p[6];
        } else {
            if ((p[0]&15)!=j->tx) return bad(f,bit);
            a->status=p[0]>>4;
            a->q=j->sign*(dm_decode(u16(p+1),j->pmax,65535)-j->zero)/j->ratio;
            a->rate=j->sign*dm_decode(u16(p+3)>>4,j->vmax,4095)/j->ratio;
            a->torque_nm=j->sign*dm_decode(u16(p+4)&4095,j->tmax,4095)*j->ratio*j->efficiency;
            a->temperature=p[6]>p[7]?p[6]:p[7];
        }
        a->time_us=now;
        a->seq++;
        f->seen|=bit;
        f->malformed&=~bit;
        return 1;
    }
    return 0;
}

uint32_t ns_feedback_input(const NsFeedback *f,const NsMap *m,uint32_t now,NsInput *in) {
    if (!in) return 0;
    in->feedback_mask=0;
    in->fault_mask=NS_ALL;
    in->peak_temperature=0;
    if (!f || !ns_map_valid(m)) return 0;
    uint32_t active=0;
    in->fault_mask=f->malformed;
    for (unsigned i=0;i<6;i++) {
        const NsMotor *a=f->motor+i;
        unsigned bit=1u<<i;
        if (!(f->seen&bit) || now-a->time_us>m->timeout_us) continue;
        in->feedback_mask|=bit;
        if (a->temperature>in->peak_temperature) in->peak_temperature=a->temperature;
        if (i==2 || i==5) in->wheel_rate[i>=3]=a->rate;
        else {
            in->hip_q[i-(i>=3)]=a->q;
            in->hip_rate[i-(i>=3)]=a->rate;
            if (a->status==1) active|=bit;
            if (a->status>1) in->fault_mask|=bit;
        }
    }
    return active;  /* C620 supplies no DM-style enable acknowledgement */
}

int ns_pack(const NsMap *m,unsigned action,const NsOutput *o,NsBatch *b) {
    if (!b) return 0;
    memset(b,0,sizeof(*b));
    if (!ns_map_valid(m) || action>NS_DM_TORQUE || m->group_exclusive!=1 ||
        m->calibration_verified!=1) return 0;
    int run=action==NS_DM_TORQUE;
    if (run && (!o || o->fault ||
          !((o->enable_mask==NS_DM_MASK && o->phase==NS_HOLD) ||
            (o->enable_mask==NS_ALL && o->phase==NS_RUN)))) return 0;
    NsBatch tmp={0};
    for (unsigned i=0;i<2;i++) {
        const NsWheelMap *w=m->wheel+i;
        float t=run?o->torque[wheel[i]]:0.f;
        if (!isfinite(t) || (run && o->phase==NS_HOLD && t!=0.f)) return 0;
        float amps=w->sign*t/(w->gearbox_nm_per_a*w->extra*w->efficiency);
        if (!isfinite(amps) || fabsf(amps)>w->limit_a) return 0;
        uint16_t cmd=(uint16_t)(int16_t)lroundf(amps*(16384.f/20.f));
        unsigned id=group(w->id),k=0;
        while (k<tmp.count && (tmp.frame[k].id!=id || tmp.frame[k].bus!=w->bus)) k++;
        if (k==tmp.count) tmp.count++;
        NsFrame *r=tmp.frame+k;
        r->bus=w->bus; r->id=(uint16_t)id; r->dlc=8;
        unsigned slot=((w->id-1)%4)*2;
        r->data[slot]=(uint8_t)(cmd>>8);
        r->data[slot+1]=(uint8_t)cmd;
    }
    for (unsigned i=0;i<4;i++) {
        const NsJointMap *j=m->joint+i;
        NsFrame *r=tmp.frame+tmp.count++;
        r->id=j->tx; r->dlc=8; r->bus=j->bus;
        if (!run) {
            memset(r->data,255,7);
            r->data[7]=action==NS_DM_ON?0xfc:0xfd;
        } else {
            float arm=o->torque[hip[i]];
            if (!isfinite(arm) || fabsf(arm)>j->limit_nm) return 0;
            float t=j->sign*arm/(j->ratio*j->efficiency);
            if (!isfinite(t) || fabsf(t)>j->tmax) return 0;
            unsigned u=(unsigned)lroundf((1.f+t/j->tmax)*2047.5f);
            /* MIT pure torque. q and dq at midpoint, Kp=Kd=0. */
            r->data[0]=0x80; r->data[2]=0x80;
            r->data[6]=(uint8_t)(u>>8); r->data[7]=(uint8_t)u;
        }
    }
    *b=tmp;
    return 1;
}
