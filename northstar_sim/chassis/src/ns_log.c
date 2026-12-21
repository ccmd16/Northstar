#include "ns_log.h"
#include <string.h>

_Static_assert(sizeof(float)==4 && ATOMIC_INT_LOCK_FREE==2,"Require 32-bit floats and lock-free index");
static void put(uint8_t *p,uint32_t x) {
    for (int i=0;i<4;i++) p[i]=(uint8_t)(x>>(8*i));
}
static void putf(uint8_t *p,float f) {
    uint32_t x; memcpy(&x,&f,4); put(p,x);
}
static uint32_t crc32(const uint8_t *p,unsigned count) {
    uint32_t x=0xffffffffu;
    for (unsigned i=0;i<count;i++) {
        x^=p[i];
        for (unsigned k=0;k<8;k++) x=(x>>1)^((x&1)?0xedb88320u:0u);
    }
    return ~x;
}

void ns_journal_init(NsJournal *q) {
    atomic_init(&q->head,0); atomic_init(&q->tail,0);
    q->seq=q->dropped=0;
}
int ns_log_push(NsJournal *q,uint32_t now,const NsInput *s,const NsCycle *cy) {
    if (!q || !s || !cy) return 0;
    unsigned h=atomic_load_explicit(&q->head,memory_order_relaxed);
    unsigned t=atomic_load_explicit(&q->tail,memory_order_acquire);
    q->seq++;
    if (h-t>=NS_LOG_DEPTH) {q->dropped++;return 0;}
    uint8_t *p=q->slot[h%NS_LOG_DEPTH].data;
    memcpy(p,"NSL1",4); put(p+4,q->seq);put(p+8,now);put(p+12,q->dropped);
    const NsOutput *o=&cy->out;
    put(p+16,o->fault);
    p[20]=(uint8_t)cy->gate; p[21]=(uint8_t)o->phase; p[22]=(uint8_t)s->mode;
    p[23]=(uint8_t)o->enable_mask; p[24]=(uint8_t)cy->fresh; p[25]=(uint8_t)cy->dm_enabled;
    p[26]=(uint8_t)o->clipped; p[27]=(uint8_t)s->fault_mask;
    p[28]=(uint8_t)s->fresh_imu; p[29]=(uint8_t)s->fresh_rc; p[30]=(uint8_t)s->supported;
    p[31]=(uint8_t)s->safety_ok;
    const float f[]={s->voltage,s->peak_temperature,s->pitch,s->roll,s->pitch_rate,s->yaw_rate,
        s->velocity_cmd,s->yaw_cmd,s->length_cmd,o->target_velocity,o->target_yaw,o->target_length,
        o->estimated_length[0],o->estimated_length[1],o->filtered_velocity,o->position_error,
        s->hip_q[0],s->hip_q[1],s->hip_q[2],s->hip_q[3],
        s->hip_rate[0],s->hip_rate[1],s->hip_rate[2],s->hip_rate[3],
        s->wheel_rate[0],s->wheel_rate[1],o->torque[0],o->torque[1],o->torque[2],
        o->torque[3],o->torque[4],o->torque[5],o->raw[0],o->raw[1],o->raw[2],
        o->raw[3],o->raw[4],o->raw[5],s->dt};
    _Static_assert(sizeof(f)==156,"NSL1 format");
    for (unsigned i=0;i<39;i++) putf(p+32+4*i,f[i]);
    put(p+188,crc32(p,188));
    atomic_store_explicit(&q->head,h+1,memory_order_release);
    return 1;
}

int ns_log_pop(NsJournal *q,NsRecord *record) {
    if (!q || !record) return 0;
    unsigned t=atomic_load_explicit(&q->tail,memory_order_relaxed);
    if (t==atomic_load_explicit(&q->head,memory_order_acquire)) return 0;
    *record=q->slot[t%NS_LOG_DEPTH];
    atomic_store_explicit(&q->tail,t+1,memory_order_release);
    return 1;
}
