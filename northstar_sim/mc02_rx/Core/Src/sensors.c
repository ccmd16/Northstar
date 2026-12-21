#include "board.h"
#include <string.h>

/* BMI088 on SPI2. Configure only volatile sensor registers. */
static int bmi(int accel,uint8_t reg,uint8_t *dst,unsigned n,int write){
    uint8_t tx[8]={0},rx[8]={0};
    unsigned prefix=(!write && accel)?2:1;
    if(n>6 || (write && n!=1))return 0;
    tx[0]=write ? reg : (uint8_t)(reg|0x80u);
    if(write)tx[1]=*dst;
    uint16_t cs=accel?GPIO_PIN_0:GPIO_PIN_3;
    HAL_GPIO_WritePin(GPIOC,cs,GPIO_PIN_RESET);
    HAL_StatusTypeDef rc=HAL_SPI_TransmitReceive(&imu_spi,tx,rx,prefix+n,2);
    HAL_GPIO_WritePin(GPIOC,cs,GPIO_PIN_SET);
    if(rc!=HAL_OK)return 0;
    if(!write)memcpy(dst,rx+prefix,n);
    return 1;
}
static int set_bmi(int accel,uint8_t reg,uint8_t value,uint8_t mask){
    uint8_t v=0;
    if(!bmi(accel,reg,&value,1,1))return 0;
    HAL_Delay(5);
    return bmi(accel,reg,&v,1,0) && (v&mask)==(value&mask);
}
void imu_init(void){
    uint8_t a=0,g=0;
    HAL_Delay(50);
    (void)bmi(1,0,&a,1,0); /* first rising CS selects SPI */
    HAL_Delay(2);
    int ok_a=bmi(1,0,&a,1,0);
    int ok_g=bmi(0,0,&g,1,0);
    diag.imu_ids=((uint32_t)a<<8)|g;
    if(ok_a && ok_g && a==0x1e && g==0x0f &&
       set_bmi(1,0x7d,4,4) && set_bmi(1,0x7c,0,3) &&
       set_bmi(1,0x40,0xab,0xff) && set_bmi(1,0x41,0,3) &&
       set_bmi(0,0x11,0,0xa0) && set_bmi(0,0x0f,0,7) &&
       set_bmi(0,0x10,0x82,7)){
        HAL_Delay(50);
        diag.imu_setup=1;
    }else diag.imu_errors++;
}
static int32_t i16(const uint8_t *b){
    int v=b[0]+256*b[1];
    return v>=32768?v-65536:v;
}
void imu_poll(void){
    uint8_t a[6],g[6];
    if(!diag.imu_setup)return;
    if(!bmi(1,0x12,a,6,0)||!bmi(0,0x02,g,6,0)){
        diag.imu_errors++;return;
    }
    for(int i=0;i<3;i++){
        diag.acc[i]=i16(&a[i*2]);diag.gyro[i]=i16(&g[i*2]);
    }
    measure_tilt(&diag);
    diag.imu_ms=HAL_GetTick();diag.imu_samples++;
}
void voltage_poll(void){
    if(!diag.adc_ready)return;
    if(HAL_ADC_Start(&voltage_adc)!=HAL_OK || HAL_ADC_PollForConversion(&voltage_adc,2)!=HAL_OK){
        (void)HAL_ADC_Stop(&voltage_adc);
        diag.adc_errors++;return;
    }
    uint32_t raw=HAL_ADC_GetValue(&voltage_adc);
    if(HAL_ADC_Stop(&voltage_adc)!=HAL_OK || raw==0 || raw>=65535){
        diag.adc_errors++;return;
    }
    diag.adc_raw=raw;diag.adc_ms=HAL_GetTick();diag.adc_samples++;
}

/* SD v2 over extension SPI3, one read-only boot probe before CAN starts.
 * Only initialization, operating condition and READ_SINGLE_BLOCK are present.
 * The sector stays private. Only the card stage and CRC match are retained. */
static int card_fail;
static uint8_t exchange(uint8_t value){
    uint8_t v=0xff;
    if(card_fail || HAL_SPI_TransmitReceive(&card_spi,&value,&v,1,3)!=HAL_OK)card_fail=1;
    return v;
}
static void card_release(void){
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);
    (void)exchange(0xff);
}
static uint8_t command(uint8_t cmd,uint32_t arg){
    switch(cmd){
    case 0:case 8:case 17:case 41:case 55:case 58:break;
    default:card_fail=1;return 0xff;
    }
    card_release();
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);
    (void)exchange(0xff);
    (void)exchange(0x40|cmd);
    for(int shift=24;shift>=0;shift-=8)(void)exchange((uint8_t)(arg>>shift));
    (void)exchange(cmd==0?0x95:cmd==8?0x87:0x01);
    for(int i=0;i<10 && !card_fail;i++){
        uint8_t r=exchange(0xff);
        if(!(r&0x80))return r;
    }
    return 0xff;
}
static uint32_t card_word(void){
    uint32_t r=0;
    for(int i=0;i<4;i++)r=(r<<8)|exchange(0xff);
    return r;
}
void sd_identify(void){
    uint8_t block[512];
    diag.sd_stage=1;
    for(int i=0;i<12;i++)(void)exchange(0xff);
    if(command(0,0)!=1)goto done;
    diag.sd_stage=2;
    if(command(8,0x1aa)!=1 || (card_word()&0xfffu)!=0x1aau)goto done;
    diag.sd_stage=3;
    uint32_t start=HAL_GetTick();
    for(;;){
        uint8_t status=command(55,0);
        if(status>1)goto done;
        status=command(41,0x40000000u);
        if(!status)break;
        if(status!=1 || HAL_GetTick()-start>1100)goto done;
        HAL_Delay(5);
    }
    diag.sd_stage=4;
    if(command(58,0)!=0 || !(card_word()&0x80000000u))goto done;
    if(command(17,0)!=0)goto done;
    diag.sd_stage=5;
    start=HAL_GetTick();
    uint8_t token;
    do{token=exchange(0xff);}while(token==0xff && !card_fail && HAL_GetTick()-start<250);
    if(token!=0xfe)goto done;
    for(unsigned i=0;i<sizeof(block) && !card_fail;i++)block[i]=exchange(0xff);
    uint16_t crc=(uint16_t)exchange(0xff)<<8;
    crc|=exchange(0xff);
    if(card_fail)goto done;
    diag.sd_stage=6;
    if(crc==sector_crc(block,sizeof(block))){
        diag.block_crc_ok=1;diag.sd_stage=7;
    }
done:
    card_release();
}
