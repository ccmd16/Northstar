/* 主机测试替换硬件和 Zephyr 依赖，实际的读帧、匹配及收尾逻辑来自 main.c。 */
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include "JointRead.h"
#ifndef ETIMEDOUT
#define ETIMEDOUT 110
#endif
struct device { int dummy; };
struct can_frame { uint32_t id; uint8_t dlc,flags,data[8]; };
static const struct device *bus, *uart;
static struct {int ready,initError;} CanWatch;
static struct {uint32_t CCCR,TXBRP;} hw;
static int mode,txPin,scenario,sends,done;
#define FDCAN1 (&hw)
#define FDCAN_CCCR_INIT 1u
#define FDCAN_CCCR_CCE 2u
#define FDCAN_CCCR_DAR 64u
#define FDCAN_CCCR_MON 32u
#define BIT(n) (1u<<(n))
#define K_SEM_DEFINE(x,y,z) int x
#define K_NO_WAIT 0
#define K_MSEC(x) (x)
#define ARG_UNUSED(x) ((void)(x))
#define LL_GPIO_MODE_INPUT 0
#define LL_GPIO_MODE_ALTERNATE 2
#define LL_GPIO_SetPinMode(x,y,z) (txPin=(z))
#define LL_GPIO_SetAFPin_0_7(x,y,z) ((void)0)
#define CAN_MODE_LISTENONLY 0x20
#define CAN_MODE_NORMAL 0
#define SET_BIT(x,y) ((x)|=(y))
#define CLEAR_BIT(x,y) ((x)&=~(y))
#define snprintk snprintf
#define sendText(x) ((void)x)
#define device_is_ready(x) 1
#define k_sem_reset(x) (done=0)
#define k_sem_give(x) (done=1)
#define k_sem_take(x,t) (done?0:-1)
#define k_sleep(t) ((void)0)
static int can_stop(const struct device *dev) {hw.CCCR|=3; return 0;}
static int can_set_mode(const struct device *dev,int m) {mode=m; hw.CCCR=mode|3; return 0;}
static int can_start(const struct device *dev) {hw.CCCR&=~3u;return 0;}
volatile struct
{
    uint32_t magic, request, running, finished;
    int32_t error;
    uint32_t sent, replies, duplicate;
    uint32_t replyId[JointReadCount], value[JointReadCount];
} JointWatch;

static volatile unsigned waiting;
static volatile int txError;
static K_SEM_DEFINE(txComplete, 0, 1);

static void captureReply(const struct can_frame *f)
{
    unsigned index = waiting - 1u;
    uint32_t value;
    if (index >= JointReadCount || f->flags != 0 || f->id == JointReadId ||
        f->id == 0x201 || f->id == 0x202 ||
        !JointReadReply(index, f->data, f->dlc, &value)) {
        return;
    }
    if ((JointWatch.replies & BIT(index)) != 0u) {
        JointWatch.duplicate |= BIT(index);
        return;
    }
    JointWatch.replyId[index] = f->id;
    JointWatch.value[index] = value;
    JointWatch.replies |= BIT(index);
}


static int can_send(const struct device *dev,const struct can_frame *p,int timeout,
                    void (*cb)(const struct device *,int,void *),void *arg)
{
    const unsigned regs[3]={8,7,10};
    assert(mode==0 && hw.CCCR==64 && txPin==2 && sends<12 && !timeout);
    assert(p->id==0x7ff && p->dlc==8 && !p->flags);
    assert(p->data[0]==3+sends/3 && !p->data[1] && p->data[2]==0x33 && p->data[3]==regs[sends%3]);
    assert(!p->data[4] && !p->data[5] && !p->data[6] && !p->data[7]);
    ++sends;
    if(scenario==1)return -EIO;
    if(scenario==2)return 0;
    cb(dev,scenario==3?-EIO:0,arg);
    if(scenario==3 || scenario==4)return 0;
    struct can_frame f=*p;
    f.id=p->data[0]+16;
    f.data[4]=0x34;f.data[5]=0x12;
    f.flags=1;captureReply(&f);f.flags=0;
    f.dlc=4;captureReply(&f);f.dlc=8;
    f.data[2]=0x55;captureReply(&f);f.data[2]=0x33;
    f.data[0]+=1;captureReply(&f);f.data[0]-=1;
    f.data[3]+=1;captureReply(&f);f.data[3]-=1;
    f.id=0x202;captureReply(&f);f.id=p->data[0]+16;
    assert(!(JointWatch.replies & BIT(sends-1)));
    captureReply(&f);
    if(scenario==5)captureReply(&f);
    return 0;
}
static void sent(const struct device *dev, int error, void *arg)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(arg);
    txError = error;
    k_sem_give(&txComplete);
}

/* Zephyr 4.4 的 M_CAN 驱动不支持 ONE_SHOT，限在停止配置期间设置硬件禁止重发位。 */
static int switchBus(bool query)
{
    int rc = can_stop(bus);
    if (rc != 0) {
        return rc;
    }
    rc = can_set_mode(bus, query ? CAN_MODE_NORMAL : CAN_MODE_LISTENONLY);
    if (rc != 0) {
        return rc;
    }
    const uint32_t config = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    if ((FDCAN1->CCCR & config) != config || FDCAN1->TXBRP != 0u) {
        return -EBUSY;
    }
    if (query) {
        SET_BIT(FDCAN1->CCCR, FDCAN_CCCR_DAR);
    } else {
        CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_DAR);
    }
    return can_start(bus);
}

static int readJoints(void)
{
    if (FDCAN1->TXBRP != 0u || (FDCAN1->CCCR & FDCAN_CCCR_MON) == 0u) {
        return -EBUSY;
    }
    int rc = switchBus(true);
    if (rc != 0) {
        return rc;
    }
    /* 确认无待发帧、禁止重发后才接通 PD1。保持上拉，退出时先断开发送脚。 */
    if (FDCAN1->CCCR != FDCAN_CCCR_DAR || FDCAN1->TXBRP != 0u) {
        return -EIO;
    }
    LL_GPIO_SetAFPin_0_7(GPIOD, LL_GPIO_PIN_1, LL_GPIO_AF_9);
    LL_GPIO_SetPinMode(GPIOD, LL_GPIO_PIN_1, LL_GPIO_MODE_ALTERNATE);
    for (unsigned i = 0; i < JointReadCount; ++i) {
        struct can_frame frame = {.id = JointReadId, .dlc = 8, .flags = 0};
        if (!JointReadPacket(i, frame.data) || FDCAN1->CCCR != FDCAN_CCCR_DAR ||
            FDCAN1->TXBRP != 0u) {
            return -EIO;
        }
        k_sem_reset(&txComplete);
        txError = -ETIMEDOUT;
        waiting = i + 1;
        rc = can_send(bus, &frame, K_NO_WAIT, sent, NULL);
        if (rc != 0) {
            return rc;
        }
        if (k_sem_take(&txComplete, K_MSEC(20)) != 0 || txError != 0) {
            return txError != 0 ? txError : -ETIMEDOUT;
        }
        ++JointWatch.sent;
        /* 逐项等待，超时保持未读标记，不重发、不补零。 */
        k_sleep(K_MSEC(25));
        waiting = 0;
    }
    return 0;
}

static void checkRequest(void)
{
    if (JointWatch.request == 0u) {
        return;
    }
    uint32_t trigger = JointWatch.request;
    JointWatch.request = 0;
    if (trigger != 0x52443336u || !CanWatch.ready || JointWatch.running) {
        return;
    }
    JointWatch.running = 1;
    JointWatch.sent = 0;
    JointWatch.replies = 0;
    JointWatch.duplicate = 0;
    int rc = readJoints();
    LL_GPIO_SetPinMode(GPIOD, LL_GPIO_PIN_1, LL_GPIO_MODE_INPUT);
    waiting = 0;
    int restore = switchBus(false);
    if (restore != 0 || FDCAN1->CCCR != FDCAN_CCCR_MON) {
        CanWatch.initError = restore != 0 ? restore : -EIO;
        CanWatch.ready = 0;
        rc = CanWatch.initError;
    }
    JointWatch.error = rc;
    JointWatch.request = 0;
    ++JointWatch.finished;
    JointWatch.running = 0;
    if (!device_is_ready(uart)) {
        return;
    }
    char text[120];
    snprintk(text, sizeof(text), "DM READ sent=%u mask=%03X duplicate=%03X rc=%d listen=%u\r\n",
             JointWatch.sent, JointWatch.replies, JointWatch.duplicate, rc, CanWatch.ready);
    sendText(text);
    for (unsigned i = 0; i < JointReadCount; ++i) {
        if ((JointWatch.replies & BIT(i)) != 0u) {
            uint8_t request[8];
            JointReadPacket(i, request);
            snprintk(text, sizeof(text), "DM id=%u rid=%02X rx=%03X value=%u\r\n",
                     request[0], request[3], JointWatch.replyId[i], JointWatch.value[i]);
            sendText(text);
        }
    }
}


int main(void)
{
    uint8_t scratch[8];
    for(unsigned i=12;i<65536;i++)assert(!JointReadPacket(i,scratch));
    for(scenario=0;scenario<=5;scenario++){
        hw.CCCR=32;mode=32;txPin=0;sends=0;CanWatch.ready=1;
        JointWatch.request=0;checkRequest();
        JointWatch.request=1;checkRequest();assert(!sends && !txPin);
        JointWatch.request=0x52443336u;checkRequest();
        assert(txPin==0 && hw.CCCR==32 && mode==32 && waiting==0 && !JointWatch.running);
        const int count=scenario>=1&&scenario<=3?1:12;
        assert(sends==count);
        assert((JointWatch.error!=0)==(count==1));
        assert(JointWatch.replies==(scenario==0||scenario==5?4095:0));
        assert(JointWatch.sent==(count==1?0:12));
        assert(JointWatch.duplicate==(scenario==5?4095:0));
        if(!scenario)for(int i=0;i<12;i++)assert(JointWatch.value[i]==0x1234 && JointWatch.replyId[i]==19+i/3);
        checkRequest();assert(sends==count);
    }
    puts("PASS: silent boot, trigger guard, all 12 exact frames, missing/wrong/duplicate replies, TX errors, timeout, listen restored");
}
