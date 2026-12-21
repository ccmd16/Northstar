#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "measure.h"

static void send_fake(NsObserver *o, unsigned id, unsigned b, uint32_t t){
    NsFrame f={.bus=1,.id=id,.dlc=8,.data={b,0x23,0x45,0x67,0x89,0xab,0xcd,0xef}};
    assert(ns_observe_frame(o,NULL,&f,t)==0);
}
int main(void){
    NsObserver s;
    ns_observe_init(&s);
    uint32_t hw[5]={0x20,0,0,0,0};
    Diagnostics d={0};
    measure_publish(&s,&d,0,0,hw);
    assert(!g_ns_rx.expected_recent && !g_ns_rx.rc_valid && g_ns_rx.rc_age_ms==UINT32_MAX);
    assert(g_ns_rx.bytes==208 && g_ns_sources.seq_end==g_ns_rx.seq && !(g_ns_rx.seq&1));
    assert(sector_crc((const uint8_t*)"123456789",9)==0x31c3);
    d.acc[2]=10923;measure_tilt(&d);
    assert(d.gravity_mg==1000 && d.sensor_pitch_mdeg==0 && d.sensor_roll_mdeg==0);
    d.acc[0]=-6306;measure_tilt(&d);assert(abs(d.sensor_pitch_mdeg-30000)<20);
    d.acc[0]=0;d.acc[1]=6306;measure_tilt(&d);assert(abs(d.sensor_roll_mdeg-30000)<20);
    send_fake(&s,0x201,1,0xfffffff0u);
    send_fake(&s,0x201,1,1000);
    send_fake(&s,0x202,0,2000);
    for(int i=3;i<=6;i++)send_fake(&s,0x10+i,i,3000);
    send_fake(&s,0,4,4000);
    measure_publish(&s,&d,5,5000,hw);
    assert(g_ns_rx.expected_recent==63 && !g_ns_rx.id_mismatch && g_ns_rx.used==7);
    assert(g_ns_sources.source[0].gap_max_us==1016 && g_ns_sources.source[0].low==0x67452301);
    assert(g_ns_sources.source[0].high==0xefcdab89);
    send_fake(&s,0x13,4,6000);
    send_fake(&s,0x201,0xe0,6000);
    measure_publish(&s,&d,7,7000,hw);
    assert(g_ns_rx.id_mismatch==5 && g_ns_rx.expected_recent==58);
    measure_publish(&s,&d,4294975,8000,hw);
    assert(g_ns_rx.expected_recent==0 && !g_ns_rx.id_mismatch);
    uint8_t rc[18]={0,4,32,0,1,0x58};
    assert(ns_observe_dbus(&s,rc,18,10000));
    measure_publish(&s,&d,5000000,11000,hw);
    assert(g_ns_rx.rc_valid && g_ns_rx.sw[0]==1 && g_ns_rx.sw[1]==1);
    rc[5]=0x78;
    assert(ns_observe_dbus(&s,rc,18,12000));
    measure_publish(&s,&d,5000001,12000,hw);
    assert(g_ns_rx.sw[0]==3 && g_ns_rx.sw[1]==1 && g_ns_rx.rc_valid);
    assert(g_ns_rx.txbc==0 && g_ns_rx.tx_pending==0);
    measure_publish(&s,&d,5000060,71000,hw);
    assert(!g_ns_rx.rc_valid);
    assert(!ns_observe_dbus(&s,rc,17,74000));
    for(int i=0;i<40;i++)send_fake(&s,0x300+i,6,80000);
    measure_publish(&s,&d,5000070,81000,hw);
    assert(g_ns_rx.used==32 && g_ns_rx.overflow==15);
    puts("PASS CAN1 order, ID mismatch, stale/wrap, RC switches, overflow, tilt, CRC16 and SWD layout");
    return 0;
}
