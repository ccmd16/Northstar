#include "board.h"
#include "ns_h7_monitor.h"

static NsObserver observer;
int main(void){
    board_setup();
    ns_observe_init(&observer);
    int listening=monitor_start();
    if(!listening)diag.error|=0x200;
    uint32_t sample=0, voltage=0, watch=0;
    diag.stage=3;
    for(;;){
        if(listening){
            if(FDCAN1->IR&FDCAN_IR_RF0L){
                FDCAN1->IR=FDCAN_IR_RF0L;
                diag.fifo_lost++;
            }
            for(unsigned i=0;i<12;i++){
                NsH7Result r=ns_h7_monitor_one(&observer,NULL,&hfdcan1,1,FDCAN_RX_FIFO0,now_us());
                if(r==NS_H7_EMPTY)break;
                if(r==NS_H7_CONFIG){
                    diag.error|=0x400;listening=0;break;
                }
                if(r==NS_H7_READ){diag.read_errors++;break;}
            }
        }
        dbus_poll(&observer);
        elrs_poll();
        uint32_t ms=HAL_GetTick();
        if(ms-sample>=5){imu_poll();sample=ms;}
        if(ms-voltage>=100){voltage_poll();voltage=ms;}
        if(!watch || ms-watch>=500){
            uint32_t bus[]={FDCAN1->CCCR,FDCAN1->TXBC,FDCAN1->TXBRP,FDCAN1->PSR,FDCAN1->ECR};
            measure_publish(&observer,&diag,HAL_GetTick(),now_us(),bus);
            watch=ms;
        }
    }
}
