#include "ns_h7_monitor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static FDCAN_RxHeaderTypeDef frame;
static uint32_t available, reads, status, poll, selected;
int HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *h) { return h->state; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo) {
    (void)h; selected=fifo; ++poll; return available;
}
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data) {
    (void)h; assert(fifo==selected && available);
    *hdr=frame; ++reads; memset(data,0xa5,64); return (int)status;
}
int main(void) {
    NsObserver obs;
    ns_observe_init(&obs);
    FDCAN_GlobalTypeDef regs={.CCCR=FDCAN_CCCR_MON};
    FDCAN_HandleTypeDef h={.Instance=&regs,.Init={FDCAN_MODE_BUS_MONITORING,FDCAN_FRAME_CLASSIC,16,0},
                           .state=HAL_FDCAN_STATE_BUSY};
    const uint32_t f0=FDCAN_RX_FIFO0, f1=FDCAN_RX_FIFO1;
    #define READ(bus,location) ns_h7_monitor_one(&obs,NULL,&h,bus,location,reads*1000u)
    assert(ns_h7_monitor_one(&obs,NULL,NULL,1,f0,0)==NS_H7_CONFIG);
    assert(READ(0,f0)==NS_H7_CONFIG && READ(1,f1)==NS_H7_CONFIG && READ(1,9)==NS_H7_CONFIG);
    h.Init.Mode=0; assert(READ(1,f0)==NS_H7_CONFIG);
    h.Init.Mode=FDCAN_MODE_BUS_MONITORING;
    h.Init.FrameFormat=1; assert(READ(1,f0)==NS_H7_CONFIG);
    h.Init.FrameFormat=FDCAN_FRAME_CLASSIC;
    h.state=0; assert(READ(1,f0)==NS_H7_CONFIG);
    h.state=HAL_FDCAN_STATE_BUSY;
    regs.CCCR=0; assert(READ(1,f0)==NS_H7_CONFIG);
    regs.CCCR=FDCAN_CCCR_MON|FDCAN_CCCR_INIT; assert(READ(1,f0)==NS_H7_CONFIG);
    regs.CCCR=FDCAN_CCCR_MON|FDCAN_CCCR_FDOE; assert(READ(1,f0)==NS_H7_CONFIG);
    regs.CCCR=FDCAN_CCCR_MON;
    assert(!poll && !reads);
    assert(READ(1,f0)==NS_H7_EMPTY && !reads);
    available=5; status=HAL_ERROR; assert(READ(1,f0)==NS_H7_READ && reads==1);
    status=HAL_OK;
    frame.DataLength=15u<<NS_MOCK_SHIFT;
    assert(READ(1,f0)==NS_H7_REJECTED);
    frame.DataLength=FDCAN_DLC_BYTES_8;
    frame.FDFormat=1; assert(READ(1,f0)==NS_H7_REJECTED);
    frame.FDFormat=0; frame.Identifier=0x800; assert(READ(1,f0)==NS_H7_REJECTED);
    frame.Identifier=0x201; frame.RxFrameType=1; assert(READ(1,f0)==NS_H7_REJECTED);
    frame.RxFrameType=0; frame.IdType=1; assert(READ(1,f0)==NS_H7_REJECTED);
    assert(obs.invalid==5 && obs.used==0);
    frame.IdType=0;
    for (unsigned n=0;n<=8;n++) {
        frame.DataLength=n<<NS_MOCK_SHIFT;
        assert(READ(1,f0)==NS_H7_OBSERVED && obs.used==1 && obs.id[0].last.dlc==n);
        for (unsigned j=0;j<8;j++) assert(obs.id[0].last.data[j]==(j<n?0xa5:0));
    }
    h.Init.RxFifo1ElmtsNbr=4;
    assert(READ(2,f1)==NS_H7_OBSERVED && selected==f1 && obs.used==2 && obs.id[1].last.bus==2);
    assert(obs.id[0].count==9 && obs.id[0].gap_max_us==1000 && reads==16);
    printf("Synthetic HAL RX shifts=%i OK\n",NS_MOCK_SHIFT);
    return 0;
}
