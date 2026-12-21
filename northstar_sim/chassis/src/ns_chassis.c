#include "ns_chassis.h"
#include "ns_vmc.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp(float x,float lo,float hi) { return fmaxf(lo,fminf(x,hi)); }
static float move(float x,float to,float step) { return x+clamp(to-x,-step,step); }
static float blend(float a,float b,float u) { return a+(b-a)*u; }
static int finite_n(const float *p,unsigned n) {
    for (unsigned i=0;i<n;++i) if (!isfinite(p[i])) return 0;
    return 1;
}
static int wheel(unsigned i) { return i==2||i==5; }
static float hi_length(const NsConfig *cfg) { return cfg->nodes[NS_NODES-1].length; }

uint32_t ns_sizeof(unsigned which) {
    const uint32_t sizes[]={sizeof(NsConfig),sizeof(NsInput),sizeof(NsOutput),sizeof(NsController),sizeof(NsNode)};
    return which<5?sizes[which]:0;
}

int ns_check_config(const NsConfig *g) {
    if (!g) return 0;
    const float p[]={g->dt,g->radius,g->track,g->joint_limit,g->wheel_limit,g->max_velocity,
        g->max_yaw,g->height_rate,g->stop_v,g->start_v,g->max_tilt,g->max_temp,
        g->max_joint_rate,g->max_wheel_rate,g->tracking_limit,g->tracking_timeout};
    for (unsigned i=0;i<sizeof(p)/sizeof(*p);i++) if (!isfinite(p[i])||p[i]<=0) return 0;
    if (g->dt>.01f || g->stop_v>=g->start_v || g->max_tilt>1.f ||
        g->tracking_timeout<g->dt || g->tracking_limit>.1f) return 0;
    const float vmc[]={g->vmc_stiffness,g->vmc_damping,g->vmc_force_limit};
    if (!finite_n(vmc,3) || vmc[0]<0 || vmc[1]<0 || vmc[2]<0 ||
        ((vmc[0]>0 || vmc[1]>0) != (vmc[2]>0))) return 0;
    if (!isfinite(g->turn_fraction) || g->turn_fraction<0 || g->turn_fraction>1 ||
        !isfinite(g->turn_limit_n) || g->turn_limit_n<0 ||
        ((g->turn_fraction>0) != (g->turn_limit_n>0)) ||
        (g->turn_fraction>0 && !g->vmc_force_limit)) return 0;
    for (unsigned i=0;i<NS_NODES;i++) {
        const NsNode *n=g->nodes+i;
        if (g->turn_fraction>0 && (!isfinite(n->mass_height) || n->mass_height<=0)) return 0;
        const float v[]={n->length,n->angle,n->delta,n->carrier_slope,n->length_slope,n->angle_slope};
        if (!finite_n(v,6) || n->length<=0 || n->length_slope<=0 ||
            (i && (n->length<=n[-1].length||n->delta<=n[-1].delta)) ||
            !finite_n(n->ground_q,4)||!finite_n(n->bench_q,4)||
            !finite_n(n->ground_ff,6)||!finite_n(n->bench_ff,6)) return 0;
        for (unsigned j=0;j<6;j++) if (!finite_n(n->gain[j],NS_NX)) return 0;
    }
    return 1;
}

void ns_reset(NsController *c,float length) {
    if (!c) return;
    memset(c,0,sizeof(*c));
    c->length=length;
}

static void stop(NsController *c,NsOutput *o,uint32_t fault) {
    const float length=c->length;
    const uint32_t previous=c->fault;
    ns_reset(c,length);
    c->fault=previous|fault;
    c->phase=c->fault?NS_FAULT:NS_SAFE;
    memset(o,0,sizeof(*o));
    o->fault=c->fault;
    o->phase=c->phase;
    o->target_length=length;
}

static const NsNode *segment(const NsConfig *g,float x,int delta,float *u) {
    unsigned i=0;
    while (i<NS_NODES-2 && x>(delta?g->nodes[i+1].delta:g->nodes[i+1].length)) i++;
    const NsNode *a=&g->nodes[i];
    float lo=delta?a[0].delta:a[0].length,hi=delta?a[1].delta:a[1].length;
    *u=clamp((x-lo)/(hi-lo),0,1);
    return a;
}

static uint32_t validate(const NsConfig *g,const NsInput *in) {
    uint32_t fault=0;
    const float s[]={in->pitch,in->roll,in->pitch_rate,in->yaw_rate,in->voltage,
        in->peak_temperature,in->velocity_cmd,in->yaw_cmd,in->length_cmd,in->dt};
    if (!finite_n(s,10)||!finite_n(in->hip_q,4)||!finite_n(in->hip_rate,4)||
        !finite_n(in->wheel_rate,2)) return NS_F_NUMERIC;
    if (in->mode>NS_BALANCE || in->safety_ok!=1u || in->supported>1u) fault|=NS_F_MODE;
    if (in->dt<.65f*g->dt || in->dt>1.5f*g->dt) fault|=NS_F_TIME;
    if (in->fresh_rc!=1u) fault|=NS_F_RC;
    if (in->fresh_imu!=1u) fault|=NS_F_IMU;
    if (in->feedback_mask!=63u || in->fault_mask) fault|=NS_F_MOTOR;
    if (in->voltage<=g->stop_v) fault|=NS_F_VOLTAGE;
    if (fabsf(in->pitch)>g->max_tilt || fabsf(in->roll)>g->max_tilt) fault|=NS_F_TILT;
    if (in->peak_temperature>=g->max_temp) fault|=NS_F_THERMAL;
    for (unsigned i=0;i<4;i++) if (fabsf(in->hip_rate[i])>g->max_joint_rate) fault|=NS_F_SPEED;
    for (unsigned i=0;i<2;i++) {
        if (fabsf(in->wheel_rate[i])>g->max_wheel_rate) fault|=NS_F_SPEED;
        float diff=in->hip_q[2*i+1]-in->hip_q[2*i];
        if (diff<g->nodes[0].delta-.30f || diff>g->nodes[NS_NODES-1].delta+.25f ||
            fabsf(in->hip_q[2*i])>1.6f || fabsf(in->hip_q[2*i+1])>1.8f) fault|=NS_F_WORKSPACE;
    }
    return fault;
}

static void observe(NsController *c,const NsConfig *g,const NsInput *in,NsOutput *o) {
    float v=0;
    for (int side=0;side<2;side++) {
        int i=side*2;
        float u,delta=in->hip_q[i+1]-in->hip_q[i];
        const NsNode *a=segment(g,delta,1,&u);
        float slope=blend(a[0].carrier_slope,a[1].carrier_slope,u);
        float local=in->hip_rate[i]+slope*(in->hip_rate[i+1]-in->hip_rate[i]);
        v+=.5f*g->radius*(in->wheel_rate[side]+local+in->pitch_rate);
        float ds=blend(a[0].length_slope,a[1].length_slope,u);
        o->estimated_length[side]=blend(a[0].length,a[1].length,u)+
            (delta-blend(a[0].delta,a[1].delta,u))*ds;
    }
    float a=c->initialized?in->dt/(.002f+in->dt):1.f;
    c->v=blend(c->v,v,a);
    c->yaw_rate=blend(c->yaw_rate,in->yaw_rate,a);
    c->pitch_rate=blend(c->pitch_rate,in->pitch_rate,a);
    for (int i=0;i<4;i++) c->hip_rate[i]=blend(c->hip_rate[i],in->hip_rate[i],a);
    c->initialized=1;
    o->velocity=v;
    o->filtered_velocity=c->v;
    o->yaw_rate=c->yaw_rate;
}

void ns_step(NsController *c,const NsConfig *g,const NsInput *in,NsOutput *o) {
    if (!o) return;
    memset(o,0,sizeof(*o));
    if (!c || !in || !ns_check_config(g)) {
        if (c) stop(c,o,NS_F_CONFIG);
        else {o->fault=NS_F_CONFIG; o->phase=NS_FAULT;}
        return;
    }
    uint32_t fault=validate(g,in);
    if (!isfinite(c->length) || c->length<g->nodes[0].length-1e-6f ||
        c->length>hi_length(g)+1e-6f) fault|=NS_F_CONFIG;
    int neutral=fabsf(in->velocity_cmd)<.001f && fabsf(in->yaw_cmd)<.001f;
    if (in->mode==NS_STOP) {
        if (!fault && in->reset_fault && neutral && in->voltage>=g->start_v) c->fault=0;
        if (fault || c->fault || !neutral || in->voltage<g->start_v) {stop(c,o,fault);return;}
        if (c->mode!=NS_STOP) ns_reset(c,c->length);
        c->seen_safe=1;
        c->mode=NS_STOP;
        c->ready_time=fminf(c->ready_time+in->dt,1.f);
        c->phase=(c->ready_time>=.15f)?NS_READY:NS_SAFE;
        o->phase=c->phase; o->target_length=c->length;
        return;
    }
    if (c->fault || fault) {stop(c,o,fault);return;}
    if (c->mode==NS_STOP) {
        if (!c->seen_safe || c->phase!=NS_READY || !neutral || in->voltage<g->start_v ||
            fabsf(in->pitch)>.14f || fabsf(in->roll)>.14f ||
            (in->mode==NS_BALANCE && !in->supported)) {stop(c,o,NS_F_MODE);return;}
        c->mode=in->mode; c->phase=in->mode==NS_BENCH?NS_HOLD:NS_RUN;
    }
    if (in->mode!=c->mode) {stop(c,o,NS_F_MODE);return;}
    if (in->mode==NS_BALANCE && !in->supported) {
        c->contact_loss+=in->dt;
        if (c->contact_loss>=.020f) {stop(c,o,NS_F_CONTACT);return;}
    } else c->contact_loss=0.f;
    observe(c,g,in,o);
    float dt=in->dt;
    /* Compare to the rate-limited trajectory, not a fresh operator step.
     * Evaluate the encoder estimate from the last applied reference. */
    float miss=fmaxf(fabsf(o->estimated_length[0]-c->length),fabsf(o->estimated_length[1]-c->length));
    c->tracking_time=miss>g->tracking_limit?c->tracking_time+dt:fmaxf(0,c->tracking_time-dt);
    if (miss>1.6f*g->tracking_limit || c->tracking_time>=g->tracking_timeout) {
        float a=o->estimated_length[0], b=o->estimated_length[1];
        stop(c,o,NS_F_TRACKING);
        o->estimated_length[0]=a; o->estimated_length[1]=b;
        return;
    }
    int bench=c->mode==NS_BENCH;
    float ltarget=clamp(in->length_cmd,g->nodes[0].length,hi_length(g));
    float speed=clamp((ltarget-c->length)*8.f,-g->height_rate,g->height_rate);
    c->length_rate=move(c->length_rate,speed,.18f*dt);
    c->length=clamp(c->length+dt*c->length_rate,g->nodes[0].length,hi_length(g));
    float u;
    const NsNode *n=segment(g,c->length,0,&u);
    const float *q0=bench?n[0].bench_q:n[0].ground_q;
    const float *q1=bench?n[1].bench_q:n[1].ground_q;
    float x[NS_NX]={0};
    c->velocity_cmd=move(c->velocity_cmd,bench?0:clamp(in->velocity_cmd,-g->max_velocity,g->max_velocity),.7f*dt);
    c->yaw_cmd=move(c->yaw_cmd,bench?0:clamp(in->yaw_cmd,-g->max_yaw,g->max_yaw),2.4f*dt);
    if (!bench) {
        /* Operator requests a speed, not a time-integrated waypoint. Forget
         * tracking lag while driving/braking. Reacquire position hold at rest,
         * so a stationary disturbance is still corrected instead of written off. */
        if (fabsf(c->velocity_cmd)>.0001f) c->driving=1;
        else if (fabsf(c->v)<.016f) c->driving=0;
        if (c->driving) c->position_error*=1.f-16.f*dt;
        if (fabsf(c->yaw_cmd)>.0001f) c->turning=1;
        else if (fabsf(c->yaw_rate)<.025f) c->turning=0;
        if (c->turning) c->yaw_error*=1.f-12.f*dt;
        c->position_error=clamp(c->position_error+(c->v-c->velocity_cmd)*dt,-.20f,.20f);
        c->yaw_error=clamp(c->yaw_error+(c->yaw_rate-c->yaw_cmd)*dt,-.25f,.25f);
    }
    x[0]=c->position_error; x[1]=in->pitch; x[6]=c->yaw_error;
    x[7]=c->v-c->velocity_cmd; x[8]=c->pitch_rate; x[13]=c->yaw_rate-c->yaw_cmd;
    for (int j=0;j<4;j++) {
        o->target_q[j]=blend(q0[j],q1[j],u);
        x[2+j]=in->hip_q[j]-o->target_q[j];
        x[9+j]=c->hip_rate[j]-c->length_rate*(q1[j]-q0[j])/(n[1].length-n[0].length);
        if (fabsf(x[2+j])>.40f || (c->ready_time>0 && fabsf(x[2+j])>.09f)) {
            stop(c,o,NS_F_WORKSPACE);return;
        }
    }
    c->ready_time=0;
    /* LQR supplies support, swing and balance. Do not add gravity twice.
       Project only the small axial residual, then limit the total torque. */
    float residual[6]={0};
    if (!bench && g->vmc_force_limit>0) {
        /* Flat-floor estimate of lateral load transfer. Independently optional.
           Be conservative around a pivot turn, where encoder slip is likely. */
        if (g->turn_fraction>0 && fabsf(c->v)>.03f && fabsf(c->yaw_rate)>.08f) {
            float mh=blend(n[0].mass_height,n[1].mass_height,u);
            float transfer=g->turn_fraction*mh*c->v*c->yaw_rate/g->track;
            if (!isfinite(transfer)) {stop(c,o,NS_F_NUMERIC);return;}
            o->turn_transfer_n=clamp(transfer,-g->turn_limit_n,g->turn_limit_n);
        }
        for (int side=0;side<2;side++) {
            NsLeg leg;
            if (!ns_vmc_state(g,in->hip_q+side*2,c->hip_rate+side*2,&leg)) {
                stop(c,o,NS_F_WORKSPACE);return;
            }
            float f=g->vmc_stiffness*(c->length-leg.length)+g->vmc_damping*(c->length_rate-leg.dlength);
            float load=side?o->turn_transfer_n:-o->turn_transfer_n;
            /* Positive leg angle points rearward, z_down = L*cos(angle). */
            float axial=clamp(f,-g->vmc_force_limit,g->vmc_force_limit)+load*cosf(leg.angle);
            float moment=-load*leg.length*sinf(leg.angle);
            if (!isfinite(f) || !ns_vmc_torque(&leg,axial,moment,residual+side*3)) {
                stop(c,o,NS_F_NUMERIC);return;
            }
        }
    }
    for (int j=0;j<6;j++) {
        float y=0;
        if (bench) {
            if (!wheel(j)) {
                int k=j-(j>2);
                y=blend(n[0].bench_ff[j],n[1].bench_ff[j],u)-90.f*x[2+k]-2.8f*x[9+k];
            }
        } else {
            y=blend(n[0].ground_ff[j],n[1].ground_ff[j],u);
            for (int k=0;k<NS_NX;k++) y-=blend(n[0].gain[j][k],n[1].gain[j][k],u)*x[k];
            y+=residual[j];
        }
        if (!isfinite(y)) {stop(c,o,NS_F_NUMERIC);return;}
        float cap=wheel(j)?g->wheel_limit:g->joint_limit;
        o->raw[j]=y;
        o->torque[j]=clamp(y,-cap,cap);
        if (fabsf(y)>cap) o->clipped|=1u<<j;
    }
    c->overload=o->clipped?c->overload+dt:fmaxf(0,c->overload-2*dt);
    if (c->overload>.16f) {stop(c,o,NS_F_OVERLOAD);return;}
    o->enable_mask=bench?0x1bu:0x3fu;
    o->phase=c->phase;
    o->position_error=c->position_error; o->yaw_error=c->yaw_error;
    o->target_velocity=c->velocity_cmd; o->target_yaw=c->yaw_cmd; o->target_length=c->length;
}
