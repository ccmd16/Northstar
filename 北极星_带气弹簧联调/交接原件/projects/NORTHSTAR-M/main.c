#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include "Control.h"
#include "Ports.h"
#include "VehicleProfile.h"

bool z_arm_on_enter_cpu_idle(void)
{
    return false;
}

typedef struct {
    Sample u;
    Control s;
    uint32_t worst, lost;
} Report;

K_MSGQ_DEFINE(records, sizeof(Report), 3, 4);

static void printLine(const char *line)
{
    const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(usart1));
    while (*line) uart_poll_out(dev,*line++);
}

static void logger(void *a, void *b, void *c)
{
    Report r;
    char line[256];
    while (true) {
        k_msgq_get(&records,&r,K_FOREVER);
        const Sample *u = &r.u;
        const Control *s = &r.s;
        snprintk(line,sizeof line,"NS14 " VEHICLE_TAG " t=%u mode=%d state=%d fault=%d key=%d permit=%d bus=%d imu=%d pitch=%d roll=%d rate=%d yaw=%d rc=%d,%d,%d,%d,%d,%u,%d,%u dt=%d worst=%u lost=%u\r\n",
            u->now,profile.mode,s->phase,s->fault,u->key,u->permit,u->busOk,u->imuOk,
            (int)(1000*u->pitch),(int)(1000*u->roll),(int)(1000*u->rate),(int)(1000*u->yaw),
            u->rc.valid,u->rc.a,u->rc.b,(int)(1000*u->rc.drive),(int)(1000*u->rc.turn),
            u->now-u->rc.tick,u->rc.lq,u->now-u->rc.linkTick,(int)(u->dt*1000000),r.worst,r.lost);
        printLine(line);
        for (int i = 0; i < 6; ++i) {
            const Motor *m = &u->motor[i];
            snprintk(line,sizeof line,"M%d %d %u %d %d %d %d %d %d %d %d\r\n",
                i+1,m->valid,u->now-m->tick,m->state,(int)(m->pos*1000),(int)(m->speed*1000),
                (int)(m->load*1000),m->temp,m->rotor,(int)(s->demand[i]*1000),(int)(s->out[i]*1000));
            printLine(line);
        }
    }
}
K_THREAD_DEFINE(printer,3072,logger,NULL,NULL,NULL,8,0,0);

int main(void)
{
    static Report r;
    Frame frames[5];
    Control *s = &r.s;
    if (!PortsInit(&profile)) {
        printLine("NS14 INIT FAILED - NO TX\r\n");
        return 1;
    }
    uint32_t last = k_cycle_get_32(), logged = 0;
    int64_t next = k_uptime_ticks();
    while (true) {
        next += k_ms_to_ticks_ceil64(3);
        uint32_t begin = k_cycle_get_32();
        r.u.dt = k_cyc_to_us_floor32(begin-last) * 1.e-6f;
        last = begin;
        PortsSample(&r.u,&profile);
        int previous = s->phase;
        ControlStep(s,&profile,&r.u);
        if (previous == Idle && s->phase == Check && !PortsConnect()) ControlStop(s,BusError);
        int count = ControlFrames(s,&profile,frames);
        for (int i = 0; i < count; ++i) {
            bool drive = s->live && s->phase != Locked;
            if (drive && k_cyc_to_us_floor32(k_cycle_get_32()-begin) > 2300) {
                ControlStop(s,Timing);
                break;
            }
            if (!PortsSend(&frames[i],drive)) {
                ControlStop(s,TxError);
                break;
            }
        }
        if (s->phase == Locked && !s->live && previous != Idle) PortsDisconnect();
        uint32_t cost = k_cyc_to_us_floor32(k_cycle_get_32()-begin);
        if (cost > r.worst) r.worst = cost;
        if (r.u.now-logged >= 100 || s->phase != previous) {
            logged = r.u.now;
            if (k_msgq_put(&records,&r,K_NO_WAIT)) ++r.lost;
        }
        if (k_uptime_ticks() >= next) {
            if (s->phase >= Ready && s->phase < Locked) ControlStop(s,Timing);
            next = k_uptime_ticks();
        }
        k_sleep(K_TIMEOUT_ABS_TICKS(next));
    }
}
