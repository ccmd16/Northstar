#include "ns_observe.h"
#include <string.h>

void ns_observe_init(NsObserver *s) {
    if (s) memset(s,0,sizeof(*s));
}
int ns_observe_frame(NsObserver *s,const NsMap *map,const NsFrame *rx,uint32_t now) {
    if (!s || !rx) return -1;
    if (!rx->bus || rx->id>0x7ff || rx->dlc>8) {s->invalid++;return -1;}
    unsigned i=0;
    while (i<s->used && (s->id[i].last.bus!=rx->bus || s->id[i].last.id!=rx->id)) ++i;
    if (i==NS_OBS_IDS) s->overflow++;
    else {
        NsObservedId *a=&s->id[i];
        if (i==s->used) {
            s->used++;
            a->gap_min_us=UINT32_MAX;
        } else {
            uint32_t gap=now-a->latest_us;
            if (gap>0x7fffffffu) {s->invalid++;return -1;}
            if (gap<a->gap_min_us) a->gap_min_us=gap;
            if (gap>a->gap_max_us) a->gap_max_us=gap;
        }
        a->count++;
        a->latest_us=now;
        a->last=*rx;
        memset(a->last.data+rx->dlc,0,8u-rx->dlc);
    }
    if (!ns_map_valid(map)) return 0;
    int result=ns_receive(&s->fb,map,rx,now);
    if (result<0) s->malformed++;
    if (!result) s->unrelated++;
    return result;
}
int ns_observe_dbus(NsObserver *s,const uint8_t *p,size_t n,uint32_t now) {
    if (!s) return 0;
    int ok=ns_dbus_read(&s->rc,p,n,now);
    if (ok) s->rc_ok++;else s->rc_bad++;
    return ok;
}
void ns_observe_snapshot(const NsObserver *s,const NsMap *map,const NsRcMap *rcmap,
                         const NsImuMap *imu,const float q[4],const float gyro[3],
                         uint32_t stamp,uint32_t now,NsObservation *o) {
    if (!o) return;
    memset(o,0,sizeof(*o));
    for (unsigned j=0;j<6;j++) o->age_us[j]=UINT32_MAX;
    if (!s) return;
    memcpy(o->raw_channel,s->rc.raw,sizeof(o->raw_channel));
    memcpy(o->switches,s->rc.switches,sizeof(o->switches));
    /* 50 ms only controls the passive UI flag. Actual RC rules come from rcmap. */
    o->fresh_radio_frame=s->rc.valid && now-s->rc.time_us<=50000u;
    ns_rc_input(&s->rc,rcmap,now,NS_STOP,&o->input);
    ns_attitude_input(imu,q,gyro,stamp,now,&o->input);
    if (ns_map_valid(map)) {
        o->have_map=1;
        o->dm_enabled=ns_feedback_input(&s->fb,map,now,&o->input);
        for (unsigned i=0;i<6;i++) {
            if (!(s->fb.seen&(1u<<i))) continue;
            o->age_us[i]=now-s->fb.motor[i].time_us;
            if (i==2 || i==5) {
                o->wheel_raw_current[i/3]=s->fb.motor[i].raw_current;
                o->wheel_count[i/3]=s->fb.motor[i].rotor_count;
            } else o->dm_status[i-(i>=3)]=s->fb.motor[i].status;
        }
    }
    /* This object is always unsuitable for authorizing a drive request. */
    o->input.mode=NS_STOP;
    o->input.safety_ok=0;
}
