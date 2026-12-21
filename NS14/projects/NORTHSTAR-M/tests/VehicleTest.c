/* 只供 Windows 离线试验，无硬件接口。假参数不能导出给实车构建。 */
#include "Control.h"
#include <math.h>
#include <string.h>
#include <assert.h>
#define API __declspec(dllexport)
static Profile p;
static Control s;
static Sample u;
static Frame frames[5];

static int tick(void)
{
    u.now += 3;
    u.rc.tick = u.rc.linkTick = u.now;
    for (int i = 0; i < 6; ++i) u.motor[i].tick = u.now;
    ControlStep(&s,&p,&u);
    return ControlFrames(&s,&p,frames);
}

static void init(int mode,int axis,int active)
{
    memset(&u,0,sizeof u);
    memset(&p,0,sizeof p);
    memset(&s,0,sizeof s);
    p.mode = mode;
    p.activeHips = active;
    p.axis = axis;
    p.pulse = -.25f;
    p.duration = 20;
    p.ramp = .12f;
    p.saturation = .25f;
    p.maxPitch = .55f;
    p.maxRoll = .65f;
    p.armTilt = .1f;
    p.radius = .1f;
    p.maxSpeed = .35f;
    p.maxError = 1;
    p.accel = 1;
    p.rcMs = 50;
    p.wheelMs = p.hipMs = 10;
    p.forward = 1;
    u.dt = .003f;
    u.rc.a = u.rc.b = 2;
    u.rc.lq = 98;
    u.busOk = u.permit = u.imuOk = u.rc.valid = true;
    for (int i = 0; i < 6; ++i) {
        AxisCfg *m = &p.motor[i];
        m->feedback = m->output = i == 0 ? -1 : 1;
        m->limit = i < 2 ? 10.f : 20.f;
        m->measuredMax = m->speedMax = 40;
        m->temperature = 70;
        u.motor[i].valid = true;
        if (i < 2) {
            p.wheelNmPerAmp[i] = 1;
            continue;
        }
        HipCfg *h = &p.hip[i-2];
        h->scale = 1;
        h->min = -2;
        h->max = 2;
        h->tolerance = .6f;
        h->kp = 280;
        h->kd = 4;
    }
}

static int arm(void)
{
    for (int i = 0; i < 400; ++i) {
        u.key = true;
        assert(tick()==0);
    }
    u.key = false;
    tick();
    u.key = true;
    for (int i = 0; i < 350; ++i) assert(tick()==0);
    u.key = false;
    for (int i = 0; i < 350; ++i) tick();
    if (p.mode == Observe) return tick();
    assert(s.phase==Ready);
    u.rc.a = 1;
    tick();
    assert(s.phase==Second);
    u.rc.b = 1;
    int n = tick();
    if (s.phase == Enabling) {
        for (int i = 0; i < n; ++i) {
            if (frames[i].id != 0x200) {
                assert(frames[i].id>=3 && frames[i].id<=6 && frames[i].data[7]==0xfc);
                u.motor[frames[i].id-1].state = 1;
            }
        }
    }
    for (int i = 0; i < 45; ++i) n = tick();
    assert(s.phase==Run);
    return n;
}

API int tests(void)
{
    int passed = 0;
    init(Observe,0,1);
    assert(arm()==1 && frames[0].id==0x7ff && frames[0].data[2]==0xcc);
    ++passed;
    init(Preview,0,1);
    assert(arm()==4 && !s.live);
    for (int i = 0; i < 4; ++i) assert(frames[i].id==0x7ff && frames[i].data[0]==3+i);
    ++passed;
    for (int i=0;i<6;++i) {
        init(Axis,i,i>=2);
        assert(arm()==1);
        assert(frames[0].id==(i<2?0x200:i+1));
        assert(fabsf(s.out[i])==.25f);
        if (i==0) assert(frames[0].data[0]==0 && frames[0].data[1]==204 && frames[0].data[3]==0);
        if (i==1) assert(frames[0].data[0]==0 && frames[0].data[2]==255 && frames[0].data[3]==52);
        u.rc.a = 3;
        assert(tick()==1 && s.phase==Locked);
        ++passed;
    }
    init(Support,0,1);
    assert(arm()==4 && frames[0].id==3 && frames[3].id==6);
    ++passed;
    init(Balance,0,0);
    assert(arm()==1 && frames[0].id==0x200);
    ++passed;
    for (int f=1;f<=16;++f) {
        init(Balance,0,1);
        assert(arm()==5);
        int want = f;
        switch(f) {
        case Stop: u.key=true; break;
        case RemoteLost: u.rc.tick-=100; break;
        case PermitLost: u.permit=false; break;
        case BusError: u.busOk=false; break;
        case Timing: u.dt=.006f; break;
        case Sensor: u.pitch=NAN; break;
        case Stale: u.motor[5].tick-=12; break;
        case Driver: u.motor[2].state=8; break;
        case Hot: u.motor[3].rotor=85; break;
        case Pose: u.pitch=-.7f; break;
        case Travel: u.motor[4].pos=2; break;
        case Speed: u.motor[0].speed=50; break;
        case Overload: u.motor[1].load=45; break;
        case TimeLimit: s.elapsed=25; break;
        case Invalid: u.motor[5].pos=NAN; break;
        case TxError: ControlStop(&s,TxError); break;
        }
        ControlStep(&s,&p,&u);
        assert(s.phase==Locked && s.fault==want);
        for (int j=0;j<3;++j) {
            assert(ControlFrames(&s,&p,frames)==5);
            for(int k=0;k<8;++k) assert(frames[0].data[k]==0);
            for(int k=1;k<5;++k) assert(frames[k].data[7]==0xfd);
        }
        u.pitch=0;
        u.key=false;
        for(int j=0;j<400;++j) assert(tick()==0 && s.phase==Locked);
        ++passed;
    }
    init(Balance,0,1);
    arm();
    p.gain[2]=-500;
    u.pitch=.3f;
    for(int j=0;j<100;++j) tick();
    assert(s.phase==Locked && s.fault==Overload);
    ++passed;
    uint8_t d[25]={0};
    d[2]=0xff; d[3]=0x9c; d[6]=17;
    Motor m={0};
    assert(MotorRead(&m,0,d,3) && fabsf(m.speed+.66427f)<.001f && m.temp==17);
    d[0]=0x13; d[1]=128; d[2]=0; d[3]=128; d[4]=8; d[5]=0;
    assert(MotorRead(&m,2,d,3) && m.state==1 && fabsf(m.pos)<.001f && fabsf(m.load)<.02f);
    assert(!MotorRead(&m,3,d,3));
    ++passed;
    Radio r={0};
    Crsf c={0};
    uint8_t low[]={0xc8,0x18,0x16,0xe0,0x3,0x1f,0xf8,0xc0,0xc7,0xa,0x56,0x80,0xf,0x7c,0xe0,0x3,0x1f,0xf8,0xc0,0x7,0x3e,0xf0,0x81,0xf,0x7c,0xc4};
    uint8_t high[]={0xc8,0x18,0x16,0xe0,0x3,0x1f,0xf8,0xc0,0x37,0xf1,0x89,0x83,0xf,0x7c,0xe0,0x3,0x1f,0xf8,0xc0,0x7,0x3e,0xf0,0x81,0xf,0x7c,0xe5};
    uint8_t link[]={0xc8,0xc,0x14,0x37,0x36,0x62,0x0,0x0,0x1,0x2,0x0,0x0,0x0,0xc};
    uint8_t lost[]={0xc8,0xc,0x14,0x37,0x36,0x0,0x0,0x0,0x1,0x2,0x0,0x0,0x0,0x51};
    int rc=0;
    for(int j=0;j<26;++j) rc=RadioFeed(&c,&r,low[j],1);
    assert(rc==1 && r.a==2 && r.b==2 && !r.drive);
    ++passed;
    for(int j=0;j<26;++j) rc=RadioFeed(&c,&r,high[j],2);
    assert(rc==1 && r.a==1 && r.b==1);
    ++passed;
    high[6]^=1;
    for(int j=0;j<26;++j) rc=RadioFeed(&c,&r,high[j],3);
    assert(rc<0 && !r.valid && r.tick==2);
    ++passed;
    for(int j=0;j<14;++j) rc=RadioFeed(&c,&r,link[j],4);
    assert(rc==0 && r.lq==98 && r.tick==2);
    ++passed;
    for(int j=0;j<14;++j) rc=RadioFeed(&c,&r,lost[j],5);
    assert(rc<0 && !r.lq);
    ++passed;
    for(int j=0;j<5;++j) RadioFeed(&c,&r,high[j],6);
    for(int j=0;j<26;++j) rc=RadioFeed(&c,&r,low[j],12);
    assert(rc==1 && r.valid);
    ++passed;
    init(Balance,0,1);
    arm();
    u.rc.linkTick-=501;
    ControlStep(&s,&p,&u);
    assert(s.phase==Locked && s.fault==RemoteLost);
    ++passed;
    init(Balance,0,1);
    arm();
    u.rc.lq=0;
    assert(tick()==5 && s.phase==Locked && s.fault==RemoteLost);
    return passed+1;
}

API void start(const double *data)
{
    init(Balance,0,1);
    p.radius = (float)data[0];
    for(int i=0;i<4;++i) {
        p.gain[i]=(float)data[1+i];
        p.hip[i].bias=(float)data[5+i];
    }
    p.motor[0].limit = p.motor[1].limit = (float)data[9];
    arm();
}

API int step(const double *in,double *out)
{
    u.pitch=(float)in[0];
    u.rate=(float)in[1];
    u.rc.drive=(float)in[2];
    for(int i=0;i<6;++i) {
        u.motor[i].pos=(float)in[3+i];
        u.motor[i].speed=(float)in[9+i];
    }
    tick();
    for(int i=0;i<6;++i) out[i]=s.out[i];
    return s.fault;
}
