#include "measure.h"
#include "crsf.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Independent bit-by-bit encoder and CRC oracle. No vendor builder in tests. */
static uint8_t crc(const uint8_t *p, size_t n) {
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int i=0; i<8; ++i) c = (c<<1) ^ ((c&0x80) ? 0xd5 : 0);
    }
    return c;
}
static void pack(uint8_t *b, const uint16_t *values) {
    memset(b, 0, 26);
    b[0]=0xc8; b[1]=24; b[2]=0x16;
    for (unsigned i=0; i<176; ++i)
        b[3+i/8] |= ((values[i/11]>>(i%11))&1u)<<(i%8);
    b[25]=crc(b+2,23);
}
static void feed(NsElrs *s, const uint8_t *b, size_t n, uint32_t ms) {
    for (size_t i=0; i<n; ++i) ns_elrs_byte(s,b[i],ms);
}
int main(void) {
    Diagnostics d={0};
    NsElrs *s=&d.elrs;
    NsElrsSample v;
    s->data.uart_ready=1;
    s->data.baud=420000;
    ns_elrs_snapshot(s,0,&v);
    assert(!v.fresh && !v.link_known && v.age_ms==UINT32_MAX && !v.rc_count);
    assert(crsf_crc8((const uint8_t*)"123456789",9)==0xbc);
    uint16_t ch[16]={0,172,992,1811,2047,144,199,1679,1,1023,1024,1500,8,1999,320,1550};
    uint8_t rc[27];
    pack(rc,ch);
    const uint8_t garbage[]={1,0xc8,0,0xc8,255,0xc8,2,0x16,0x70};
    feed(s,garbage,sizeof(garbage),1);
    assert(s->data.length_bad==3 && s->data.rc_count==0);
    feed(s,rc,9,2);
    assert(!s->data.rc_count);
    feed(s,rc+9,17,3);
    ns_elrs_snapshot(s,3,&v);
    assert(v.fresh && !v.link_known && v.rc_count==1);
    for (int i=0;i<16;i++) assert(v.raw[i]==ch[i]);
    rc[5]^=1;
    feed(s,rc,26,40);
    rc[5]^=1;
    ns_elrs_snapshot(s,50,&v);
    assert(v.crc_bad==1 && v.rc_count==1 && v.age_ms==47);
    uint8_t link[]={0xc8,12,0x14,80,132,98,0xfb,0,7,4,0,0,0,0};
    link[13]=crc(link+2,11);
    feed(s,link,14,102);
    ns_elrs_snapshot(s,103,&v);
    assert(!v.fresh && v.link_ok && v.lq==98 && v.link_known && v.link_age_ms==1);
    assert(v.snr_db==-5 && v.rssi1_dbm==-80 && v.rssi2_dbm==-132);
    feed(s,rc,26,104);
    link[5]=0;link[13]=crc(link+2,11);
    feed(s,link,14,104);
    ns_elrs_snapshot(s,104,&v);
    assert(v.fresh && v.link_known && !v.link_ok && v.link_count==2 && v.lq==0);
    ns_elrs_snapshot(s,1104,&v);
    assert(!v.link_known && !v.link_ok && !v.fresh);

    feed(s,rc,7,1110);
    feed(s,rc,26,1110);
    assert(s->data.rc_count==3);
    feed(s,rc,13,1111);
    ns_elrs_discontinuity(s);
    feed(s,rc+13,13,1111);
    ns_elrs_snapshot(s,1111,&v);
    assert(v.rc_count==3 && !v.fresh);
    feed(s,rc,13,1112);
    feed(s,rc,26,1120);
    assert(s->data.rc_count==4);
    rc[1]=25;rc[25]=3;rc[26]=crc(rc+2,24);
    feed(s,rc,27,1121);
    assert(s->data.rc_count==5);
    uint8_t other[]={0xc8,2,0x28,0};
    other[3]=crc(other+2,1);
    feed(s,other,sizeof(other),1122);
    assert(s->data.rc_count==5 && s->data.link_count==2);

    for (unsigned k=0;k<2048;k++) {
        for (unsigned j=0;j<16;j++) ch[j]=(k+197*j)&2047u;
        pack(rc,ch);
        feed(s,rc,26,1500+k);
        for (unsigned j=0;j<16;j++) assert(s->data.raw[j]==ch[j]);
    }
    assert(s->data.rc_count==2053);
    feed(s,rc,26,UINT32_MAX-19);
    ns_elrs_snapshot(s,79,&v);
    assert(v.fresh && v.age_ms==99);
    ns_elrs_snapshot(s,80,&v);
    assert(!v.fresh);
    ns_elrs_snapshot(s,0,&v);
    assert(!v.fresh);

    NsObserver o={0};
    uint32_t can[]={0x20,0,0,0,0};
    feed(s,rc,26,5000);
    measure_publish(&o,&d,5001,5001000,can);
    assert(g_ns_elrs.seq==g_ns_rx.seq && g_ns_elrs.seq==g_ns_elrs.seq_end);
    assert(g_ns_elrs.sample.fresh && g_ns_elrs.sample.age_ms==1 && g_ns_elrs.sample.raw[15]==ch[15]);
    assert(!g_ns_rx.rc_valid && !g_ns_rx.rc_ok && !g_ns_rx.sw[0] && !g_ns_rx.sw[1]);
    puts("PASS CRSF 16 x 2048 raw values, CRC, gaps, recovery, link loss, time wrap, independent DBUS");
    return 0;
}
