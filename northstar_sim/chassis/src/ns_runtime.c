#include "ns_runtime.h"
#include <math.h>
#include <string.h>

void ns_runtime_init(NsRuntime *r,const NsMap *map,float length) {
    if (!r) return;
    memset(r,0,sizeof(*r));
    if (map) r->map=*map;
    r->first_tick=1;
    ns_reset(&r->core,length);
}
static void inhibit(NsRuntime *r,NsCycle *cy,uint32_t reason) {
    r->last_fault|=reason;
    r->mode=NS_STOP;
    ns_reset(&r->core,r->core.length);
    memset(&cy->out,0,sizeof(cy->out));
    if (!ns_pack(&r->map,NS_DM_OFF,NULL,&cy->tx)) r->last_fault|=NS_F_MAP;
    r->stage=r->last_fault?NS_GATE_LOCKED:NS_GATE_IDLE;
    cy->gate=r->stage;
    cy->out.fault=r->last_fault;
    cy->out.phase=r->last_fault?NS_FAULT:NS_SAFE;
    cy->out.target_length=r->core.length;
}

void ns_runtime_step(NsRuntime *r,const NsConfig *g,const NsFeedback *fb,
                     const NsInput *sensors,uint32_t now,int bus_ok,NsCycle *cy) {
    if (!cy) return;
    memset(cy,0,sizeof(*cy));
    if (!r) {cy->out.phase=NS_FAULT;cy->out.fault=NS_F_CONFIG;cy->gate=NS_GATE_LOCKED;return;}
    if (!ns_map_valid(&r->map) || r->map.calibration_verified!=1 ||
        r->map.group_exclusive!=1) {
        /* Never address a device through an unverified map, even with an OFF packet. */
        r->last_fault|=NS_F_MAP;
        r->mode=NS_STOP;
        r->stage=cy->gate=NS_GATE_LOCKED;
        cy->out.fault=r->last_fault;cy->out.phase=NS_FAULT;
        ns_reset(&r->core,r->core.length);
        return;
    }
    if (!sensors || !fb || !ns_check_config(g)) {inhibit(r,cy,NS_F_CONFIG);return;}
    NsInput in=*sensors;
    in.dt=r->first_tick?g->dt:(now-r->last_tick)*.000001f;
    r->last_tick=now; r->first_tick=0;
    cy->dm_enabled=ns_feedback_input(fb,&r->map,now,&in);
    cy->sample=in;
    cy->fresh=in.feedback_mask;
    cy->dm_disabled_confirmed=((cy->fresh&NS_DM_MASK)==NS_DM_MASK &&
        !(in.fault_mask&NS_DM_MASK) && !cy->dm_enabled);
    if (bus_ok!=1) {inhibit(r,cy,NS_F_BUS);return;}
    if (in.mode==NS_STOP) {
        if (r->stage==NS_GATE_ACTIVE || r->stage==NS_GATE_WAIT) {
            for (unsigned i=0;i<6;i++) r->seq[i]=fb->motor[i].seq;
            r->started=now;
            r->stage=NS_GATE_STOPPING;
        }
        if (r->stage==NS_GATE_STOPPING) {
            for (unsigned i=0;i<6;i++) if ((NS_DM_MASK&(1u<<i)) && fb->motor[i].seq==r->seq[i])
                cy->dm_disabled_confirmed=0;
            if (now-r->started>=r->map.ack_timeout_us) {inhibit(r,cy,NS_F_ACK);return;}
            inhibit(r,cy,0);
            if (!r->last_fault && !cy->dm_disabled_confirmed) cy->gate=r->stage=NS_GATE_STOPPING;
            return;
        }
        if (cy->dm_enabled) {inhibit(r,cy,NS_F_ACK);return;}
        if (r->last_fault && in.reset_fault!=1) {inhibit(r,cy,r->last_fault);return;}
        ns_step(&r->core,g,&in,&cy->out);
        if (cy->out.fault) {inhibit(r,cy,cy->out.fault);return;}
        if (r->last_fault && (!cy->dm_disabled_confirmed || in.voltage<g->start_v ||
            fabsf(in.velocity_cmd)>=.001f || fabsf(in.yaw_cmd)>=.001f)) {
            inhibit(r,cy,r->last_fault);return;
        }
        r->last_fault=0;
        r->stage=NS_GATE_IDLE;
        if (!ns_pack(&r->map,NS_DM_OFF,NULL,&cy->tx)) inhibit(r,cy,NS_F_MAP);
        return;
    }
    if (r->last_fault || r->stage==NS_GATE_LOCKED) {inhibit(r,cy,r->last_fault|NS_F_MODE);return;}
    if (r->stage!=NS_GATE_IDLE && in.mode!=r->mode) {inhibit(r,cy,NS_F_MODE);return;}
    if (r->stage==NS_GATE_IDLE || r->stage==NS_GATE_WAIT) {
        /* Preflight a copy at the measured pose. Keep integrators frozen until
         * every joint has acknowledged this request in a newer frame. */
        NsController trial=r->core;
        NsOutput trial_out;
        ns_step(&trial,g,&in,&trial_out);
        if (trial_out.fault || !trial_out.enable_mask) {
            inhibit(r,cy,trial_out.fault?trial_out.fault:NS_F_MODE);return;
        }
        int first=r->stage==NS_GATE_IDLE;
        if (first) {
            if (!cy->dm_disabled_confirmed) {inhibit(r,cy,NS_F_ACK);return;}
            for (unsigned i=0;i<6;i++) r->seq[i]=fb->motor[i].seq;
            r->stage=NS_GATE_WAIT; r->started=now; r->mode=in.mode;
        }
        if (now-r->started>=r->map.ack_timeout_us) {inhibit(r,cy,NS_F_ACK);return;}
        int ready=cy->dm_enabled==NS_DM_MASK;
        for (unsigned i=0;i<6;i++) if (fb->motor[i].seq==r->seq[i]) ready=0;
        if (!ready) {
            if (!ns_pack(&r->map,NS_DM_ON,NULL,&cy->tx)) {inhibit(r,cy,NS_F_MAP);return;}
            if (!first) cy->tx.count-=4; /* only refresh C620 zeros while waiting */
            cy->gate=NS_GATE_WAIT; cy->out.phase=NS_READY;
            cy->out.target_length=r->core.length;
            return;
        }
        r->stage=NS_GATE_ACTIVE;
    }
    /* Missing or invalid telemetry is a link/drive fault. Distinguish it
     * from a valid fresh frame explicitly reporting "not enabled". */
    if (cy->fresh!=NS_ALL || in.fault_mask) {inhibit(r,cy,NS_F_MOTOR);return;}
    if (r->stage!=NS_GATE_ACTIVE || cy->dm_enabled!=NS_DM_MASK) {inhibit(r,cy,NS_F_ACK);return;}
    ns_step(&r->core,g,&in,&cy->out);
    if (cy->out.fault || !cy->out.enable_mask) {inhibit(r,cy,cy->out.fault?cy->out.fault:NS_F_MODE);return;}
    if (!ns_pack(&r->map,NS_DM_TORQUE,&cy->out,&cy->tx)) {inhibit(r,cy,NS_F_MAP);return;}
    cy->gate=r->stage;
}
