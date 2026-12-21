#include "ns_log.h"
#include "ns_observe.h"
#include "ns_sensors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

static unsigned checks;
#define CHECK(condition) do {checks++; if (!(condition)) {\
    fprintf(stderr,"FAIL %s line %d: %s\n",__FILE__,__LINE__,#condition); exit(1); }} while (0)

/* Synthetic fixtures for byte and gate tests only. No deployment map. */
static NsMap fixture(void) {
    NsMap m={0};
    m.timeout_us=8000;m.ack_timeout_us=30000;
    m.calibration_verified=m.group_exclusive=1;
    for (int i=0;i<4;i++) {
        NsJointMap j={(uint16_t)(1+i),(uint16_t)(0x40+i),2,1,0.f,1.f,1.f,12.5f,30.f,50.f,20.f};
        m.joint[i]=j;
    }
    for (int i=0;i<2;i++) {
        NsWheelMap w={1,(uint8_t)(i+1),i?-1:1,3591.f/187.f,1.f,1.f,.30f,10.f};
        m.wheel[i]=w;
    }
    return m;
}
static NsConfig dummy(void) {
    NsConfig g={0};
    g.dt=.002f;g.radius=.05f;g.track=.4686f;g.joint_limit=20;g.wheel_limit=3;
    g.max_velocity=.5f;g.max_yaw=1.5f;g.height_rate=.035f;g.stop_v=21.6f;
    g.start_v=22.2f;g.max_tilt=.35f;g.max_temp=65;g.max_joint_rate=12;g.max_wheel_rate=52;
    g.tracking_limit=.015f;g.tracking_timeout=.05f;
    for (int i=0;i<NS_NODES;i++) {
        NsNode *n=g.nodes+i;
        n->length=.17f+i*.015f;
        n->delta=.25f+i*.1f;
        n->length_slope=.15f;
        n->bench_q[1]=n->bench_q[3]=n->ground_q[1]=n->ground_q[3]=n->delta;
        n->ground_ff[2]=n->ground_ff[5]=.3f;
        n->bench_ff[0]=1;n->ground_ff[0]=-10;
    }
    return g;
}
static NsInput snapshot(void) {
    NsInput s={0};
    s.dt=.002f; s.fresh_rc=s.fresh_imu=s.safety_ok=s.supported=1;
    s.length_cmd=.2f;s.voltage=24;s.peak_temperature=28;
    s.hip_q[1]=s.hip_q[3]=.45f;
    s.feedback_mask=63;
    return s;
}
static int zero(const NsOutput *o) {
    for (unsigned i=0;i<6;i++) if (o->torque[i]!=0) return 0;
    return o->enable_mask==0;
}
static int zeros(const uint8_t *p) {
    for (unsigned i=0;i<8;i++) if (p[i]) return 0;
    return 1;
}

static void test_can(void) {
    NsMap map=fixture(); NsFeedback fb={0}; NsInput s=snapshot();
    NsFrame f={0x201,1,8,{0x1f,0xff,0xf8,0x80,0xff,0xfe,39,0}};
    CHECK(ns_map_valid(&map));
    CHECK(ns_receive(&fb,&map,&f,0xffffff00u)==1);
    CHECK(fb.motor[2].rotor_count==8191 && fb.motor[2].raw_current==-2);
    CHECK(fabsf(fb.motor[2].rate-(-1920.f*.10471975512f*187.f/3591.f))<.0001f);
    CHECK(ns_feedback_input(&fb,&map,1000,&s)==0 && s.feedback_mask==4 && s.peak_temperature==39);
    CHECK(ns_receive(&fb,&map,&f,0xfffffef0u)==-1 && fb.malformed==4);
    CHECK(ns_receive(&fb,&map,&f,1000)==1 && !fb.malformed);
    CHECK(ns_feedback_input(&fb,&map,9001,&s)==0 && !s.feedback_mask);
    f.data[0]=32; CHECK(ns_receive(&fb,&map,&f,2000)==-1);
    f.id=0x321; CHECK(ns_receive(&fb,&map,&f,2000)==0);
    f.id=0x202;f.data[0]=0; f.dlc=7;CHECK(ns_receive(&fb,&map,&f,2000)==-1);
    f.dlc=8;CHECK(ns_receive(&fb,&map,&f,2000)==1 && fb.motor[5].rate>0);
    NsFrame dm={0x40,2,8,{0x11,0x80,0x00,0x80,0x0f,0xff,39,51}};
    CHECK(ns_receive(&fb,&map,&dm,2000)==1 && fb.motor[0].status==1);
    CHECK(fabsf(fb.motor[0].q)<.00021f && fabsf(fb.motor[0].torque_nm-50)<1.e-4f);
    CHECK(fb.motor[0].temperature==51);
    dm.data[0]=0x12;CHECK(ns_receive(&fb,&map,&dm,2001)==-1);
    dm.data[0]=0xa1;CHECK(ns_receive(&fb,&map,&dm,2002)==1);
    ns_feedback_input(&fb,&map,2003,&s);CHECK(s.fault_mask&1);
    NsOutput o={0};
    o.enable_mask=63;o.phase=NS_RUN;o.torque[2]=o.torque[5]=3;o.torque[0]=10;
    NsBatch b;
    CHECK(ns_pack(&map,NS_DM_TORQUE,&o,&b) && b.count==5);
    CHECK(b.frame[0].id==0x200 && b.frame[0].data[0]==0x20 && b.frame[0].data[2]==0xe0);
    CHECK(b.frame[1].data[3]==0 && b.frame[1].data[4]==0 && b.frame[1].data[5]==0);
    CHECK(b.frame[1].data[6]==0x09 && b.frame[1].data[7]==0x99);
    CHECK(ns_pack(&map,NS_DM_OFF,NULL,&b) && b.frame[1].data[7]==0xfd && zeros(b.frame[0].data));
    CHECK(ns_pack(&map,NS_DM_ON,NULL,&b) && b.frame[1].data[7]==0xfc && zeros(b.frame[0].data));
    map.wheel[1].id=7;
    CHECK(ns_pack(&map,NS_DM_TORQUE,&o,&b) && b.count==6 && b.frame[1].id==0x1ff && b.frame[1].data[4]==0xe0);
    map.wheel[0].extra=2;
    CHECK(ns_pack(&map,NS_DM_TORQUE,&o,&b) && b.frame[0].data[0]==0x10);
    o.torque[1]=NAN; CHECK(!ns_pack(&map,NS_DM_TORQUE,&o,&b) && !b.count);
    o.torque[1]=21; CHECK(!ns_pack(&map,NS_DM_TORQUE,&o,&b) && !b.count);
    o.torque[1]=1; o.phase=NS_HOLD;o.enable_mask=NS_DM_MASK;
    CHECK(!ns_pack(&map,NS_DM_TORQUE,&o,&b));
    map.wheel[1].id=1;CHECK(!ns_map_valid(&map));
    map=fixture();map.joint[3].rx=0x40; CHECK(!ns_map_valid(&map));
    map=fixture();map.joint[0].bus=1;map.joint[0].rx=0x201;CHECK(!ns_map_valid(&map));
    map=fixture();map.joint[3].tmax=NAN;CHECK(!ns_map_valid(&map));
    map=fixture();map.group_exclusive=0; CHECK(!ns_pack(&map,NS_DM_ON,NULL,&b) && !b.count);
    map=fixture();map.calibration_verified=0; CHECK(!ns_pack(&map,NS_DM_ON,NULL,&b) && !b.count);
    CHECK(!ns_pack(&map,NS_DM_OFF,NULL,&b) && !b.count);
}

static void ready(NsController *c,NsConfig *g,NsInput *in,NsOutput *o) {
    ns_reset(c,.2f);*in=snapshot();
    for (int i=0;i<80;i++) ns_step(c,g,in,o);
    CHECK(o->phase==NS_READY && zero(o));
    in->mode=NS_BALANCE;ns_step(c,g,in,o);CHECK(o->phase==NS_RUN && o->enable_mask==63);
}
static void test_axial_vmc(void) {
    NsInput s; NsController c; NsOutput o; NsConfig g=dummy();
    g.vmc_stiffness=1400;
    CHECK(!ns_check_config(&g)); /* gain without force limit */
    g.vmc_force_limit=6;g.vmc_damping=32;
    CHECK(ns_check_config(&g));
    ready(&c,&g,&s,&o);
    s.hip_q[1]-=.05f; /* shortened left leg, 7.5 mm */
    ns_step(&c,&g,&s,&o);
    CHECK(!o.fault && fabsf(o.raw[0]+10.9f)<.0001f && fabsf(o.raw[1]-.9f)<.0001f);
    CHECK(fabsf(o.raw[2]-.3f)<.0001f && fabsf(o.raw[5]-.3f)<.0001f);
    CHECK(fabsf(o.raw[3])<.0001f && fabsf(o.raw[4])<.0001f);
    g.joint_limit=10.4f; ns_step(&c,&g,&s,&o);
    CHECK((o.clipped&1) && fabsf(o.torque[0]+10.4f)<.0001f);
    g.vmc_damping=NAN; ns_step(&c,&g,&s,&o);
    CHECK((o.fault&NS_F_CONFIG) && zero(&o));
    g=dummy();g.vmc_force_limit=6;
    CHECK(!ns_check_config(&g));
    g.vmc_stiffness=1400;g.turn_fraction=.8f;g.turn_limit_n=5.f;
    CHECK(!ns_check_config(&g)); /* requires equilibrium mass-height data */
    for (unsigned i=0;i<NS_NODES;i++) g.nodes[i].mass_height=6.6f;
    CHECK(ns_check_config(&g));
    ready(&c,&g,&s,&o);
    CHECK(o.turn_transfer_n==0);
    s.wheel_rate[0]=s.wheel_rate[1]=10.f;s.yaw_rate=1.5f;
    for (int i=0;i<20;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.turn_transfer_n==5 && fabsf(o.raw[1]+.75f)<.0001f && fabsf(o.raw[4]-.75f)<.0001f);
    s.wheel_rate[0]=s.wheel_rate[1]=-10.f;
    for (int i=0;i<20;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.turn_transfer_n==-5 && fabsf(o.raw[1]-.75f)<.0001f && fabsf(o.raw[4]+.75f)<.0001f);
    s.wheel_rate[0]=-3.f;s.wheel_rate[1]=3.f;
    for (int i=0;i<20;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.turn_transfer_n==0 && !o.fault);
}
static void test_core(void) {
    NsInput s=snapshot();NsController c; NsOutput o;NsConfig g=dummy();
    ns_reset(&c,.2f);
    s.mode=NS_BALANCE; ns_step(&c,&g,&s,&o);
    CHECK(o.fault==NS_F_MODE && zero(&o));
    for (unsigned mask=0;mask<64;mask++) {
        ready(&c,&g,&s,&o);s.feedback_mask=mask;
        ns_step(&c,&g,&s,&o);
        CHECK(mask==63?o.phase==NS_RUN:((o.fault&NS_F_MOTOR) && zero(&o)));
    }
    for (int n=0;n<12;n++) {
        ready(&c,&g,&s,&o);
        uint32_t expected[]={NS_F_RC,NS_F_IMU,NS_F_VOLTAGE,NS_F_THERMAL,NS_F_NUMERIC,NS_F_TILT,
            NS_F_SPEED,NS_F_WORKSPACE,NS_F_TIME,NS_F_MOTOR,NS_F_MODE,NS_F_CONFIG};
        switch (n) {
            case 0:s.fresh_rc=0;break;
            case 1:s.fresh_imu=0;break;
            case 2:s.voltage=g.stop_v;break;
            case 3:s.peak_temperature=g.max_temp;break;
            case 4:s.hip_rate[1]=NAN;break;
            case 5:s.roll=.36f;break;
            case 6:s.wheel_rate[1]=60;break;
            case 7:s.hip_q[0]=1.9f;break;
            case 8:s.dt=.01f;break;
            case 9:s.fault_mask=1;break;
            case 10:s.mode=NS_BENCH;break;
            case 11:g.nodes[6].gain[5][13]=NAN;break;
        }
        ns_step(&c,&g,&s,&o);CHECK((o.fault&expected[n]) && zero(&o));
        s=snapshot();g=dummy(); ns_step(&c,&g,&s,&o);
        CHECK(o.phase==NS_FAULT && zero(&o));
        s.reset_fault=1;ns_step(&c,&g,&s,&o);CHECK(o.phase==NS_SAFE && !o.fault && zero(&o));
    }
    ready(&c,&g,&s,&o);s.hip_q[1]+=.12f;
    for(int i=0;i<20;i++) ns_step(&c,&g,&s,&o);
    CHECK(!o.fault);s.hip_q[1]-=.12f;
    for(int i=0;i<30;i++) ns_step(&c,&g,&s,&o);
    CHECK(!o.fault);s.hip_q[1]+=.12f;
    for (int i=0;i<27;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.fault==NS_F_TRACKING && zero(&o));
    ready(&c,&g,&s,&o);s.hip_q[3]+=.17f;
    ns_step(&c,&g,&s,&o); CHECK(o.fault==NS_F_TRACKING && zero(&o));
    ready(&c,&g,&s,&o);s.supported=0;
    for (int i=0;i<12;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.fault==NS_F_CONTACT && zero(&o));
    ready(&c,&g,&s,&o);s.mode=NS_STOP;ns_step(&c,&g,&s,&o);CHECK(!o.fault && zero(&o));
    ready(&c,&g,&s,&o);g.joint_limit=1;
    for (int i=0;i<90;i++) ns_step(&c,&g,&s,&o);
    CHECK(o.fault==NS_F_OVERLOAD && zero(&o));
    g=dummy();s=snapshot();ns_reset(&c,.2f);
    for (int i=0;i<80;i++) ns_step(&c,&g,&s,&o);
    s.mode=NS_BENCH;s.supported=0;ns_step(&c,&g,&s,&o);
    s.velocity_cmd=.5f;s.yaw_cmd=1.5f;
    ns_step(&c,&g,&s,&o);
    CHECK(o.phase==NS_HOLD && o.enable_mask==0x1b && !o.torque[2] && !o.torque[5]);
    CHECK(!o.target_velocity && !o.target_yaw);
}

static void tick(NsRuntime *rt,NsFeedback *fb,NsInput *s,uint32_t t,NsCycle *cy,unsigned status,int bus) {
    NsConfig g=dummy();
    fb->seen=63;
    for (int i=0;i<6;i++) {
        NsMotor *a=fb->motor+i;
        a->q=(i==1||i==4)?.45f:0;
        a->seq++;a->status=(uint8_t)((status>>i)&1);a->time_us=t;a->temperature=28;
    }
    ns_runtime_step(rt,&g,fb,s,t,bus,cy);
}
static void test_runtime(void) {
    NsMap map=fixture();NsRuntime r;NsCycle cy;NsFeedback fb={0};NsInput s=snapshot();
    ns_runtime_init(&r,NULL,.2f);tick(&r,&fb,&s,0,&cy,0,1);
    CHECK(cy.gate==NS_GATE_LOCKED && cy.out.fault==NS_F_MAP && !cy.tx.count);
    map.calibration_verified=0;
    ns_runtime_init(&r,&map,.2f);tick(&r,&fb,&s,0,&cy,0,1);
    CHECK(cy.gate==NS_GATE_LOCKED && cy.out.fault==NS_F_MAP && !cy.tx.count);
    ns_runtime_step(&r,NULL,NULL,NULL,0,0,&cy);
    CHECK(cy.gate==NS_GATE_LOCKED && cy.out.fault==NS_F_MAP && !cy.tx.count);
    map.calibration_verified=1;map.group_exclusive=0;
    ns_runtime_init(&r,&map,.2f);tick(&r,&fb,&s,0,&cy,0,1);
    CHECK(cy.gate==NS_GATE_LOCKED && cy.out.fault==NS_F_MAP && !cy.tx.count);
    map=fixture();
    for (int n=0;n<8;n++) {
        ns_runtime_init(&r,&map,.2f);s=snapshot();
        uint32_t t=0xffff0000u; /* crosses timestamp wrap during ready sequence */
        for (int i=0;i<80;i++) {t+=2000;tick(&r,&fb,&s,t,&cy,0,1);}
        CHECK(cy.out.phase==NS_READY && cy.dm_disabled_confirmed && zero(&cy.out));
        s.mode=n==1?NS_BENCH:NS_BALANCE;t+=2000;tick(&r,&fb,&s,t,&cy,0,1);
        CHECK(cy.gate==NS_GATE_WAIT && cy.tx.count==5 && cy.tx.frame[1].data[7]==0xfc && zero(&cy.out));
        t+=2000;tick(&r,&fb,&s,t,&cy,3,1);
        CHECK(cy.gate==NS_GATE_WAIT && cy.tx.count==1 && zeros(cy.tx.frame[0].data) && zero(&cy.out));
        if (n==2) {
            for (int i=0;i<16;i++) {t+=2000;tick(&r,&fb,&s,t,&cy,3,1);}
            CHECK(cy.gate==NS_GATE_LOCKED && (cy.out.fault&NS_F_ACK) && zero(&cy.out));continue;
        }
        t+=2000;tick(&r,&fb,&s,t,&cy,NS_DM_MASK,1);
        CHECK(cy.gate==NS_GATE_ACTIVE && cy.tx.count==5 && !cy.out.fault);
        CHECK(zeros(cy.tx.frame[0].data)==(n==1));
        if (n==3) s.voltage=20;
        if (n==4) s.fresh_rc=0;
        if (n==5) s.safety_ok=0;
        if (n<=1) s.mode=NS_STOP;
        t+=2000;tick(&r,&fb,&s,t,&cy,n==6?3:NS_DM_MASK,n!=7);
        CHECK(cy.tx.frame[1].data[7]==0xfd && zeros(cy.tx.frame[0].data) && zero(&cy.out));
        if (n<=1) {
            CHECK(cy.gate==NS_GATE_STOPPING && !cy.dm_disabled_confirmed);
            t+=2000;tick(&r,&fb,&s,t,&cy,0,1);
            CHECK(cy.gate==NS_GATE_IDLE && cy.dm_disabled_confirmed && !cy.out.fault);
        } else CHECK(cy.gate==NS_GATE_LOCKED && cy.out.fault);
    }
}

static void test_log(const char *file) {
    NsJournal q;NsRecord data;
    NsInput s=snapshot();NsCycle cy={0};
    ns_journal_init(&q);
    FILE *sink=fopen(file,"wb");CHECK(sink);
    for (unsigned i=0;i<32;i++) CHECK(ns_log_push(&q,(i+1)*2000,&s,&cy));
    CHECK(!ns_log_push(&q,66000,&s,&cy));
    for (int i=0;i<32;i++) {CHECK(ns_log_pop(&q,&data));CHECK(fwrite(data.data,1,192,sink)==192);}
    CHECK(!ns_log_pop(&q,&data));CHECK(ns_log_push(&q,68000,&s,&cy));
    CHECK(ns_log_pop(&q,&data));CHECK(fwrite(data.data,1,192,sink)==192);CHECK(!fclose(sink));
}
static void test_sensors(void) {
    NsRcMap map={0,1,0,1,1,-1,30,50000,.5f,1.5f};
    NsRc rc;
    NsInput in=snapshot();
    uint8_t p[18]={0};
    /* Four independent centres and the right switch high. */
    uint64_t data=1024ull|(1024ull<<11)|(1024ull<<22)|(1024ull<<33)|(5ull<<44);
    for (unsigned i=0;i<6;i++) p[i]=(uint8_t)(data>>(8*i));
    CHECK(!ns_dbus_read(&rc,p,17,1));
    CHECK(ns_dbus_read(&rc,p,18,1));
    ns_rc_input(&rc,&map,5,NS_BALANCE,&in);
    CHECK(in.fresh_rc==1 && in.mode==NS_STOP && !in.yaw_cmd && !in.velocity_cmd);
    data+=660ull+(660ull<<11)+(2ull<<44);
    for (unsigned i=0;i<6;i++) p[i]=(uint8_t)(data>>(8*i));
    CHECK(ns_dbus_read(&rc,p,18,3));
    ns_rc_input(&rc,&map,5,NS_BENCH,&in);
    CHECK(in.fresh_rc && in.mode==NS_BENCH && in.velocity_cmd==.5f && in.yaw_cmd==-1.5f);
    ns_rc_input(&rc,&map,50004,NS_BENCH,&in);
    CHECK(!in.fresh_rc && !in.mode && !in.yaw_cmd && !in.velocity_cmd);
    rc.switches[0]=2;ns_rc_input(&rc,&map,5,NS_BALANCE,&in);
    CHECK(!in.fresh_rc && !in.mode);
    map.verified=0;ns_rc_input(&rc,&map,6,NS_BALANCE,&in);
    CHECK(!in.fresh_rc && !in.mode);
    NsImuMap imu={{1,0,0,0,1,0,0,0,1},{0,.02f,0},8000,1};
    float q[]={cosf(.05f),0,sinf(.05f),0},w[]={0,.22f,-.13f};
    CHECK(ns_attitude_input(&imu,q,w,0xffffff00u,10,&in));
    CHECK(fabsf(in.pitch-.1f)<1e-5f && !in.roll && fabsf(in.pitch_rate-.2f)<1e-6f && in.yaw_rate==w[2]);
    float a=.1f;
    imu.body_from_sensor[0]=cosf(a);imu.body_from_sensor[2]=sinf(a);
    imu.body_from_sensor[6]=-sinf(a);imu.body_from_sensor[8]=cosf(a);
    CHECK(ns_attitude_input(&imu,q,w,1,10,&in) && fabsf(in.pitch)<.00001f);
    imu.body_from_sensor[4]=-1;
    CHECK(!ns_attitude_input(&imu,q,w,1,10,&in) && !in.fresh_imu);
    imu.body_from_sensor[4]=1;
    CHECK(!ns_attitude_input(&imu,q,w,1,8002,&in));
    w[1]=NAN;CHECK(!ns_attitude_input(&imu,q,w,1,10,&in));
    q[2]=4;CHECK(!ns_attitude_input(&imu,q,w,1,10,&in));
}
static void test_observe(void) {
    NsObserver n;
    NsObservation o;
    NsMap map=fixture();
    NsFrame f={0x201,1,8,{0x1f,0xff,0xf8,0x80,0xff,0xfe,39,0}};
    ns_observe_init(&n);
    CHECK(ns_observe_frame(&n,NULL,&f,0xffffff00u)==0);
    CHECK(ns_observe_frame(&n,NULL,&f,0x300u)==0);
    f.bus=2;
    CHECK(ns_observe_frame(&n,NULL,&f,1000)==0);
    CHECK(n.used==2 && n.id[0].count==2 && n.id[0].gap_min_us==1024 && n.id[0].gap_max_us==1024);
    f.dlc=9;CHECK(ns_observe_frame(&n,NULL,&f,1300)<0 && n.invalid==1);
    f.dlc=1;
    for (int i=0;i<31;i++) {
        f.id=(uint16_t)i;ns_observe_frame(&n,NULL,&f,2000);
    }
    CHECK(n.used==32 && n.overflow==1 && n.id[2].last.data[1]==0);
    ns_observe_snapshot(&n,NULL,NULL,NULL,NULL,NULL,0,2100,&o);
    CHECK(!o.input.safety_ok && !o.have_map && !o.input.feedback_mask && o.age_us[5]==UINT32_MAX);
    ns_observe_init(&n);
    f.bus=1;f.id=0x201;f.dlc=8;
    CHECK(ns_observe_frame(&n,&map,&f,1000)==1);
    uint8_t p[18]={0};
    uint64_t data=1024ull|(1024ull<<11)|(1024ull<<22)|(1024ull<<33)|(7ull<<44);
    for (unsigned i=0;i<6;i++) p[i]=(uint8_t)(data>>(8*i));
    CHECK(ns_observe_dbus(&n,p,18,2200));
    NsRcMap rc={0,1,0,1,1,-1,30,50000,.5f,1.5f};
    ns_observe_snapshot(&n,&map,&rc,NULL,NULL,NULL,0,3000,&o);
    CHECK(o.input.mode==NS_STOP && !o.input.safety_ok && o.switches[0]==3 && o.input.fresh_rc);
    CHECK(o.input.feedback_mask==4 && o.wheel_count[0]==8191 && o.wheel_raw_current[0]==-2);
    CHECK(o.age_us[2]==2000 && o.age_us[0]==UINT32_MAX);
    ns_observe_snapshot(&n,&map,&rc,NULL,NULL,NULL,0,60000,&o);
    CHECK(!o.input.feedback_mask && !o.fresh_radio_frame && !o.input.fresh_rc);
    CHECK(!ns_observe_dbus(&n,p,3,60001) && n.rc_bad==1 && n.rc_ok==1);
}
int main(int argc,char **argv) {
    test_observe();
    test_sensors();
    test_axial_vmc();
    test_core();test_can();test_runtime();test_log(argc>1?argv[1]:"journal_test.nsl");
    printf("%u assertions passed, 64 feedback masks, 8 gate sequences, 12 injected faults\n",checks);
    return 0;
}
