/* PC-only replay of fabricated CAN frames. No HAL, peripherals or TX path. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "measure.h"

int main(void) {
    static NsObserver observer;
    Diagnostics board = {0};
    uint32_t hw[5] = {0x20,0,0,0,0};
    /* Synthetic decoding scales and signs; none are plant parameters. */
    NsMap map = {.timeout_us=8000, .ack_timeout_us=30000};
    const unsigned order[] = {4,3,6,5};
    for (unsigned i=0;i<4;i++) {
        unsigned id=order[i];
        map.joint[i]=(NsJointMap){.bus=1,.tx=id,.rx=0x10+id,.sign=1,.ratio=1,
            .efficiency=1,.pmax=12.5f,.vmax=30.f,.tmax=50.f,.limit_nm=1};
    }
    for (unsigned i=0;i<2;i++) {
        map.wheel[i]=(NsWheelMap){.bus=1,.id=1+i,.sign=1,.gearbox=1,.extra=1,
            .efficiency=1,.gearbox_nm_per_a=.3f,.limit_a=1};
    }
    assert(ns_map_valid(&map) && !map.calibration_verified && !map.group_exclusive);
    NsFeedback feedback = {0};
    NsInput in = {0};
    ns_observe_init(&observer);
    for (unsigned id=1; id<=6; ++id) {
        NsFrame r = {.bus=1,.id=0x200+id,.dlc=8};
        if (id>2) {
            /* RID 0x0E, illustrative little-endian data. Not a real motor. */
            r=(NsFrame){.bus=1,.id=0x10+id,.dlc=8,
                .data={id,0x00,0x33,0x0e,0x31,0x32,0x33,0x34}};
        }
        unsigned t = 1000+id*250;
        assert(ns_observe_frame(&observer,NULL,&r,t)==0);
        assert(ns_receive(&feedback,&map,&r,t)==1);
    }
    measure_publish(&observer,&board,3,3000,hw);
    assert(observer.fb.seen==0 && observer.used==6);
    printf("RX(null map) raw sources=%u candidate mask=0x%02x mismatch=0x%02x decoded mask=0x%02x\n",
        (unsigned)observer.used,(unsigned)g_ns_rx.expected_recent,
        (unsigned)g_ns_rx.id_mismatch,(unsigned)observer.fb.seen);
    assert(g_ns_rx.expected_recent==0x3fu && g_ns_rx.id_mismatch==0);
    const unsigned active=ns_feedback_input(&feedback,&map,3000,&in);
    printf("Separate ns_receive replay: fresh=0x%02x faults=0x%02x DM enabled=0x%02x\n",
        (unsigned)in.feedback_mask,(unsigned)in.fault_mask,active);
    assert(in.feedback_mask==0x3f && active==0 && in.fault_mask==0);
    /* Diagnostic only. The runtime and its additional gates are NOT executed. */
    measure_publish(&observer,&board,205,205000,hw);
    ns_feedback_input(&feedback,&map,205000,&in);
    assert(g_ns_rx.expected_recent==0 && in.feedback_mask==0);
    puts("Age test: both masks expired.");
    /* Control case: byte 2 == 0x33 is also possible for a genuine status packet. */
    NsFrame status={.bus=1,.id=0x13,.dlc=8,.data={0x13,0x80,0x33,0x0e,0x31,0x32,0x33,0x34}};
    assert(ns_receive(&feedback,&map,&status,206000)==1);
    assert(ns_feedback_input(&feedback,&map,206001,&in)==2 && in.feedback_mask==2);
    puts("Control: status with data[2]==0x33 accepted as enabled ID 3.");
    NsMap alias=map;
    alias.joint[1].tx=1; /* C620 feedback 0x201 has low byte 1. */
    assert(ns_map_valid(&alias));
    alias=map;
    alias.joint[0].rx=0x103; /* low byte 3 matches a different joint */
    assert(ns_map_valid(&alias));
    alias=map;
    alias.joint[0].rx=0x201;
    assert(!ns_map_valid(&alias));
    puts("Map: exact C620 feedback collision rejected; both low-byte aliases accepted.");
    puts("REPRODUCED on PC. No board, physical motor, send operation or state transition tested.");
    return 0;
}
