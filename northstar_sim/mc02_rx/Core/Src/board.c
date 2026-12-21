#include "board.h"
#include <string.h>

FDCAN_HandleTypeDef hfdcan1;
SPI_HandleTypeDef imu_spi, card_spi;
ADC_HandleTypeDef voltage_adc;
static UART_HandleTypeDef rc;
Diagnostics diag;

/* No actuator control or reboot path, even after peripheral faults. */
static void fail(uint32_t why){
    diag.error=why; g_ns_rx.error=why;
    __disable_irq();
    for(;;) __NOP();
}
void SysTick_Handler(void){HAL_IncTick();}
void HardFault_Handler(void){fail(0xf1);}
void MemManage_Handler(void){fail(0xf2);}
void BusFault_Handler(void){fail(0xf3);}
void UsageFault_Handler(void){fail(0xf4);}
void NMI_Handler(void){fail(0xf5);}

static void configure_clock(void){
    RCC_OscInitTypeDef osc={0};
    RCC_ClkInitTypeDef clk={0};
    if(HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY)!=HAL_OK) fail(1);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    uint32_t t=HAL_GetTick();
    while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) if(HAL_GetTick()-t>100)fail(2);
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSE;
    osc.HSEState=RCC_HSE_ON;
    osc.PLL.PLLState=RCC_PLL_ON;
    osc.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM=2; osc.PLL.PLLN=40; osc.PLL.PLLP=1;
    osc.PLL.PLLQ=6; osc.PLL.PLLR=2;
    osc.PLL.PLLRGE=RCC_PLL1VCIRANGE_3;
    osc.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
    if(HAL_RCC_OscConfig(&osc)!=HAL_OK) fail(3);
    clk.ClockType=RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 |
                  RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D1PCLK1 | RCC_CLOCKTYPE_D3PCLK1;
    clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider=RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider=RCC_HCLK_DIV2;
    clk.APB1CLKDivider=RCC_APB1_DIV2; clk.APB2CLKDivider=RCC_APB2_DIV2;
    clk.APB3CLKDivider=RCC_APB3_DIV2; clk.APB4CLKDivider=RCC_APB4_DIV2;
    if(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_3)!=HAL_OK) fail(4);
    RCC_PeriphCLKInitTypeDef p={0};
    p.PeriphClockSelection=RCC_PERIPHCLK_FDCAN|RCC_PERIPHCLK_SPI123|
                           RCC_PERIPHCLK_UART5|RCC_PERIPHCLK_UART7;
    p.FdcanClockSelection=RCC_FDCANCLKSOURCE_PLL;
    p.Spi123ClockSelection=RCC_SPI123CLKSOURCE_PLL;
    p.Usart234578ClockSelection=RCC_USART234578CLKSOURCE_D2PCLK1;
    if(HAL_RCCEx_PeriphCLKConfig(&p)!=HAL_OK ||
       HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN)!=80000000u ||
       HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123)!=80000000u ||
       HAL_RCC_GetPCLK1Freq()!=120000000u)fail(5);
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->PSC=239; TIM2->ARR=0xffffffffu;
    TIM2->EGR=TIM_EGR_UG; TIM2->CR1=TIM_CR1_CEN;
}

static void pin(GPIO_TypeDef *port,uint32_t pins,uint32_t mode,uint32_t pull,uint32_t af){
    GPIO_InitTypeDef p={.Pin=pins,.Mode=mode,.Pull=pull,.Alternate=af,
                        .Speed=GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(port,&p);
}
static void quiet_gpio(void){
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
    /* 24V1 / 24V2 and optional external 5V disabled. DBUS uses system 5VS. */
    uint32_t power=GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
    HAL_GPIO_WritePin(GPIOC,power,GPIO_PIN_RESET);
    pin(GPIOC,power,GPIO_MODE_OUTPUT_PP,GPIO_NOPULL,0);
    /* The only configured CAN alternate function is the receiver. */
    pin(GPIOD,GPIO_PIN_1,GPIO_MODE_INPUT,GPIO_PULLUP,0);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0|GPIO_PIN_3,GPIO_PIN_SET);
    pin(GPIOC,GPIO_PIN_0|GPIO_PIN_3,GPIO_MODE_OUTPUT_PP,GPIO_NOPULL,0);
    /* MC02 routes SPI2 MISO and gyro CS through the PC2_C / PC3_C pads. */
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2,SYSCFG_SWITCH_PC2_CLOSE);
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC3,SYSCFG_SWITCH_PC3_CLOSE);
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);
    pin(GPIOE,GPIO_PIN_14,GPIO_MODE_OUTPUT_PP,GPIO_NOPULL,0);
}

int monitor_start(void){
    __HAL_RCC_FDCAN_CLK_ENABLE();
    pin(GPIOD,GPIO_PIN_0,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF9_FDCAN1);
    hfdcan1.Instance=FDCAN1;
    FDCAN_InitTypeDef *f=&hfdcan1.Init;
    f->FrameFormat=FDCAN_FRAME_CLASSIC; f->Mode=FDCAN_MODE_BUS_MONITORING;
    f->AutoRetransmission=DISABLE; f->TransmitPause=DISABLE; f->ProtocolException=DISABLE;
    f->NominalPrescaler=1; f->NominalSyncJumpWidth=20;
    f->NominalTimeSeg1=59; f->NominalTimeSeg2=20;
    f->DataPrescaler=f->DataSyncJumpWidth=f->DataTimeSeg1=f->DataTimeSeg2=1;
    f->RxFifo0ElmtsNbr=64;
    f->RxFifo0ElmtSize=f->RxFifo1ElmtSize=f->RxBufferSize=FDCAN_DATA_BYTES_8;
    f->TxBuffersNbr=0; f->TxFifoQueueElmtsNbr=0;
    f->TxFifoQueueMode=FDCAN_TX_FIFO_OPERATION; f->TxElmtSize=FDCAN_DATA_BYTES_8;
    if(HAL_FDCAN_Init(&hfdcan1)!=HAL_OK ||
       HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_ACCEPT_IN_RX_FIFO0,FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
       HAL_FDCAN_Start(&hfdcan1)!=HAL_OK) return 0;
    uint32_t start=HAL_GetTick();
    while(FDCAN1->CCCR&FDCAN_CCCR_INIT) if(HAL_GetTick()-start>20)return 0;
    return (FDCAN1->CCCR&(FDCAN_CCCR_MON|FDCAN_CCCR_FDOE))==FDCAN_CCCR_MON &&
        !(FDCAN1->TXBC&(FDCAN_TXBC_NDTB|FDCAN_TXBC_TFQS)) && !FDCAN1->TXBRP &&
        (GPIOD->MODER&(3u<<2))==0;
}

static int init_spi(SPI_HandleTypeDef *s,SPI_TypeDef *unit){
    s->Instance=unit;
    SPI_InitTypeDef *p=&s->Init;
    p->Mode=SPI_MODE_MASTER; p->Direction=SPI_DIRECTION_2LINES;
    p->DataSize=SPI_DATASIZE_8BIT;
    p->CLKPolarity=unit==SPI2?SPI_POLARITY_HIGH:SPI_POLARITY_LOW;
    p->CLKPhase=unit==SPI2?SPI_PHASE_2EDGE:SPI_PHASE_1EDGE;
    p->NSS=SPI_NSS_SOFT;
    p->BaudRatePrescaler=unit==SPI2?SPI_BAUDRATEPRESCALER_32:SPI_BAUDRATEPRESCALER_256;
    p->FirstBit=SPI_FIRSTBIT_MSB; p->TIMode=SPI_TIMODE_DISABLE;
    p->CRCCalculation=SPI_CRCCALCULATION_DISABLE;
    p->NSSPMode=SPI_NSS_PULSE_DISABLE;
    p->FifoThreshold=SPI_FIFO_THRESHOLD_01DATA;
    p->MasterKeepIOState=SPI_MASTER_KEEP_IO_STATE_ENABLE;
    return HAL_SPI_Init(s)==HAL_OK;
}

static int init_adc(void){
    RCC_PeriphCLKInitTypeDef periph={0};
    periph.PeriphClockSelection=RCC_PERIPHCLK_ADC;
    periph.PLL2.PLL2M=2;periph.PLL2.PLL2N=16;periph.PLL2.PLL2P=2;
    periph.PLL2.PLL2Q=2;periph.PLL2.PLL2R=2;
    periph.PLL2.PLL2RGE=RCC_PLL2VCIRANGE_3;
    periph.PLL2.PLL2VCOSEL=RCC_PLL2VCOWIDE;
    periph.AdcClockSelection=RCC_ADCCLKSOURCE_PLL2;
    if(HAL_RCCEx_PeriphCLKConfig(&periph)!=HAL_OK)return 0;
    __HAL_RCC_ADC12_CLK_ENABLE();
    pin(GPIOC,GPIO_PIN_4,GPIO_MODE_ANALOG,GPIO_NOPULL,0);
    voltage_adc.Instance=ADC1;
    ADC_InitTypeDef *a=&voltage_adc.Init;
    a->ClockPrescaler=ADC_CLOCK_ASYNC_DIV64; a->Resolution=ADC_RESOLUTION_16B;
    a->ScanConvMode=ADC_SCAN_DISABLE; a->EOCSelection=ADC_EOC_SINGLE_CONV;
    a->NbrOfConversion=1; a->ExternalTrigConv=ADC_SOFTWARE_START;
    a->ExternalTrigConvEdge=ADC_EXTERNALTRIGCONVEDGE_NONE;
    a->ConversionDataManagement=ADC_CONVERSIONDATA_DR; a->Overrun=ADC_OVR_DATA_OVERWRITTEN;
    a->LeftBitShift=ADC_LEFTBITSHIFT_NONE;
    ADC_ChannelConfTypeDef channel={.Channel=ADC_CHANNEL_4,.Rank=ADC_REGULAR_RANK_1,
        .SamplingTime=ADC_SAMPLETIME_64CYCLES_5,.SingleDiff=ADC_SINGLE_ENDED,.OffsetNumber=ADC_OFFSET_NONE};
    return HAL_ADC_Init(&voltage_adc)==HAL_OK &&
        HAL_ADC_ConfigChannel(&voltage_adc,&channel)==HAL_OK &&
        HAL_ADCEx_Calibration_Start(&voltage_adc,ADC_CALIB_OFFSET,ADC_SINGLE_ENDED)==HAL_OK;
}

static uint8_t rc_frame[18];
static volatile uint8_t pending;
static volatile uint32_t rc_stamp;
static volatile uint32_t dropped;
void UART5_IRQHandler(void){
    static uint8_t buffer[18],len,fault;
    uint32_t status=UART5->ISR;
    if(status&(USART_ISR_PE|USART_ISR_FE|USART_ISR_NE|USART_ISR_ORE)){
        UART5->ICR=USART_ICR_PECF|USART_ICR_FECF|USART_ICR_NECF|USART_ICR_ORECF;
        fault=1;
    }
    if(status&USART_ISR_RXNE_RXFNE){
        uint8_t v=(uint8_t)UART5->RDR;
        if(len<18)buffer[len++]=v;
        else fault=1;
    }
    if(status&USART_ISR_IDLE){
        UART5->ICR=USART_ICR_IDLECF;
        if(!fault && len==18 && !pending){
            memcpy(rc_frame,buffer,18); rc_stamp=now_us();
            __DMB(); pending=1;
        } else if(fault || len) dropped++;
        len=fault=0;
    }
}
void dbus_poll(NsObserver *o){
    if(pending){
        __DMB();
        ns_observe_dbus(o,rc_frame,18,rc_stamp);
        __DMB();pending=0;
    }
    diag.rc_uart_error=dropped;
}
static int init_rc(void){
    __HAL_RCC_UART5_CLK_ENABLE();
    pin(GPIOD,GPIO_PIN_2,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF8_UART5);
    rc.Instance=UART5;
    rc.Init.BaudRate=100000;rc.Init.WordLength=UART_WORDLENGTH_9B;
    rc.Init.StopBits=UART_STOPBITS_1;rc.Init.Parity=UART_PARITY_EVEN;
    rc.Init.Mode=UART_MODE_RX;rc.Init.HwFlowCtl=UART_HWCONTROL_NONE;
    rc.Init.OverSampling=UART_OVERSAMPLING_16;
    rc.Init.ClockPrescaler=UART_PRESCALER_DIV1;
    if(HAL_UART_Init(&rc)!=HAL_OK)return 0;
    UART5->ICR=USART_ICR_IDLECF|USART_ICR_ORECF;
    SET_BIT(UART5->CR1, USART_CR1_IDLEIE | USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(UART5_IRQn,2,0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    return 1;
}

void board_setup(void){
    HAL_Init();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    quiet_gpio();
    configure_clock();
    g_ns_rx.stage=diag.stage=1;
    __HAL_RCC_SPI2_CLK_ENABLE();__HAL_RCC_SPI3_CLK_ENABLE();
    pin(GPIOC,GPIO_PIN_1|GPIO_PIN_2,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF5_SPI2);
    pin(GPIOB,GPIO_PIN_13,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF5_SPI2);
    pin(GPIOC,GPIO_PIN_10|GPIO_PIN_12,GPIO_MODE_AF_PP,GPIO_NOPULL,GPIO_AF6_SPI3);
    pin(GPIOC,GPIO_PIN_11,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF6_SPI3);
    if(init_spi(&imu_spi,SPI2))imu_init();
    else diag.imu_errors++;
    if(init_spi(&card_spi,SPI3))sd_identify();
    else diag.sd_stage=0;
    diag.adc_ready=init_adc();
    if(!diag.adc_ready)diag.adc_errors++;
    if(!init_rc())diag.error|=0x100;
    if(!elrs_uart_start())diag.error|=0x800;
    g_ns_rx.stage=diag.stage=2;
}
