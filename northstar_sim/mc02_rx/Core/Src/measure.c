#include "measure.h"
#include <string.h>
#include <math.h>
#include <stdatomic.h>

volatile RxWatch g_ns_rx;
volatile RxSources g_ns_sources;
volatile RxElrs g_ns_elrs;
static uint32_t epoch;
static const uint16_t expected[NS_EXPECTED]={0x201,0x202,0x13,0x14,0x15,0x16};
_Static_assert(sizeof(RxWatch)==52*4, "Watch ABI");
_Static_assert(sizeof(Source)==7*4, "Source ABI");
_Static_assert(sizeof(RxSources)==228*4, "Sources ABI");
_Static_assert(sizeof(RxElrs)==39*4, "ELRS ABI");

uint16_t sector_crc(const uint8_t *block, unsigned len) {
    uint16_t crc=0;
    while (len--) {
        crc ^= (uint16_t)*block++ << 8;
        for (unsigned i=0;i<8;i++) crc=(crc<<1) ^ ((crc&0x8000) ? 0x1021 : 0);
    }
    return crc;
}

void measure_tilt(Diagnostics *s) {
    float x=s->acc[0], y=s->acc[1], z=s->acc[2];
    const float k=57295.779513f; /* mdeg/rad, sensor axes only */
    s->gravity_mg=(uint32_t)(sqrtf(x*x+y*y+z*z)*(3000.f/32768.f)+.5f);
    s->sensor_pitch_mdeg=(int32_t)(k*atan2f(-x,sqrtf(y*y+z*z)));
    s->sensor_roll_mdeg=(int32_t)(k*atan2f(y,z));
}

static uint32_t age_ms(uint32_t now, uint32_t time, uint32_t any) {
    return any ? now-time : UINT32_MAX;
}
void measure_publish(const NsObserver *o, Diagnostics *s, uint32_t ms, uint32_t us,
                     const uint32_t can[5]) {
    static uint32_t last_count[NS_OBS_IDS], last_seen[NS_OBS_IDS];
    static uint32_t last_rc_count, last_rc_ms;
    RxWatch w={0};
    w.magic=NS_TAG; w.layout=NS_LAYOUT; w.bytes=sizeof(w);
    w.uptime_ms=ms; w.stage=s->stage; w.error=s->error;
    w.can_cccr=can[0]; w.txbc=can[1]; w.tx_pending=can[2];
    w.can_psr=can[3]; w.can_ecr=can[4]; w.fifo_lost=s->fifo_lost;
    w.read_errors=s->read_errors; w.used=o->used;
    w.overflow=o->overflow; w.invalid=o->invalid;
    w.rc_ok=o->rc_ok; w.rc_bad=o->rc_bad; w.rc_uart_error=s->rc_uart_error;
    if(o->rc_ok!=last_rc_count){
        last_rc_count=o->rc_ok; last_rc_ms=ms-(us-o->rc.time_us)/1000u;
    }
    w.rc_age_ms=age_ms(ms,last_rc_ms,o->rc_ok);
    w.rc_valid=o->rc.valid && w.rc_age_ms<50u;
    for(unsigned j=0;j<4;j++)w.ch[j]=o->rc.raw[j];
    w.sw[0]=o->rc.switches[0];w.sw[1]=o->rc.switches[1];
    w.imu_ids=s->imu_ids; w.imu_setup=s->imu_setup;
    w.imu_samples=s->imu_samples;w.imu_errors=s->imu_errors;
    w.imu_age_ms=age_ms(ms,s->imu_ms,s->imu_samples);
    memcpy(w.acc,s->acc,sizeof(w.acc));memcpy(w.gyro,s->gyro,sizeof(w.gyro));
    w.sensor_pitch_mdeg=s->sensor_pitch_mdeg; w.sensor_roll_mdeg=s->sensor_roll_mdeg;
    w.gravity_mg=s->gravity_mg;
    w.adc_raw=s->adc_raw;w.nominal_mv=(uint32_t)((s->adc_raw*36300u+32767u)/65535u);
    w.adc_samples=s->adc_samples; w.adc_errors=s->adc_errors;
    w.adc_age_ms=age_ms(ms,s->adc_ms,s->adc_samples);
    w.sd_stage=s->sd_stage; w.block_crc_ok=s->block_crc_ok;

    epoch+=2;
    if (!epoch) epoch=2;
    RxElrs e={.seq=epoch-1, .magic=NS_TAG, .layout=NS_LAYOUT, .bytes=sizeof(e), .seq_end=epoch};
    ns_elrs_snapshot(&s->elrs,ms,&e.sample);
    g_ns_rx.seq=g_ns_sources.seq=g_ns_elrs.seq=epoch-1;
    atomic_thread_fence(memory_order_seq_cst);
    g_ns_elrs=e;
    g_ns_sources.magic=NS_TAG;g_ns_sources.used=o->used;
    for(unsigned i=0;i<o->used;i++) {
        const NsObservedId *a=&o->id[i];
        const NsFrame *r=&a->last;
        if(last_count[i]!=a->count){
            last_count[i]=a->count;
            last_seen[i]=ms-(us-a->latest_us)/1000u;
        }
        Source f={r->id,a->count,ms-last_seen[i],a->gap_max_us,r->dlc,0,0};
        memcpy(&f.low,r->data,4);memcpy(&f.high,r->data+4,4);
        g_ns_sources.source[i]=f;
        if(r->bus!=1 || f.age_ms>=100)continue;
        for(unsigned k=0;k<NS_EXPECTED;k++) {
            if(r->id!=expected[k]) continue;
            int bad=r->dlc!=8 || (k>=2 ? (r->data[0]&15u)!=k+1 : (r->data[0]&0xe0u)!=0);
            if(bad) w.id_mismatch|=1u<<k;
            else w.expected_recent|=1u<<k;
        }
    }
    w.seq=epoch-1; w.seq_end=epoch;
    g_ns_rx=w;
    g_ns_sources.seq_end=epoch;
    atomic_thread_fence(memory_order_seq_cst);
    g_ns_elrs.seq=epoch;
    g_ns_sources.seq=epoch;
    g_ns_rx.seq=epoch;
}
