/* Test-only, synthetically addressed node. There is NO connection to a CAN device. */
#include "ns_runtime.h"
#include <string.h>
#include <stddef.h>

typedef struct {
    NsRuntime rt;
    NsFeedback fb;
} Node;
static Node n;

int fixture_open(float h,int mirror,float extra) {
    memset(&n,0,sizeof(n));
    NsMap m={0};
    m.timeout_us=7000;m.ack_timeout_us=30000;
    m.calibration_verified=m.group_exclusive=1;
    for (int i=0;i<4;i++) {
        NsJointMap hip={(uint16_t)(1+i),(uint16_t)(0x40+i),2+i/2,(int8_t)(mirror&&i>=2?-1:1),
                        0.f,1.f,1.f,12.5f,30.f,50.f,20.f};
        m.joint[i]=hip;
    }
    for (int i=0;i<2;i++) {
        NsWheelMap wheel={1,(uint8_t)(i+1),(int8_t)(mirror&&i==1?-1:1),3591.f/187.f,extra,1.f,.3f,10.f};
        m.wheel[i]=wheel;
    }
    ns_runtime_init(&n.rt,&m,h);
    return ns_map_valid(&m);
}

uint32_t fixture_tick(const NsConfig *cfg,const NsInput *sensors,NsOutput *out,
                      uint32_t now,const uint8_t *rx,uint32_t present,uint8_t *tx) {
    for (int i=0;i<6;i++) {
        if (!(present&(1u<<i))) continue;
        NsFrame frame={0};
        int wheeled=(i==2 || i==5);
        frame.bus=(uint8_t)(wheeled?1:2+i/3);
        frame.id=(uint16_t)(wheeled?0x201+i/3:0x40+i-(i>=3));
        frame.dlc=8;
        memcpy(frame.data,rx+i*8,8);
        ns_receive(&n.fb,&n.rt.map,&frame,now);
    }
    NsCycle cy;
    ns_runtime_step(&n.rt,cfg,&n.fb,sensors,now,1,&cy);
    *out=cy.out;
    memset(tx,0,40);
    for (int i=0;i<cy.tx.count;i++) {
        const NsFrame *fr=cy.tx.frame+i;
        if (fr->id!=(i?i:0x200) || fr->bus!=(i?2+(i-1)/2:1) || fr->dlc!=8) return 0xffffffffu;
        memcpy(tx+8*i,fr->data,8);
    }
    return cy.gate | (cy.tx.count<<8) | (cy.dm_enabled<<16) | (cy.dm_disabled_confirmed<<24);
}
