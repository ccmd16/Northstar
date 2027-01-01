/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ws2812_led.h"
#include "usbd_cdc_if.h"
#if defined(MC02_CHASSIS) || defined(MC02_NORTHSTAR_UPPER)
#include "friction_ctrl.h"
#include "gimbal_ctrl.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan1;
#ifdef MC02_CHASSIS
FDCAN_HandleTypeDef hfdcan2;
#endif
SPI_HandleTypeDef hspi6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_SPI6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable CPU I-Cache (Flash instructions are read-only; zero DMA coherence risk) */
  SCB_EnableICache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_SPI6_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
#ifdef MC02_NORTHSTAR_UPPER
  /* Northstar 上板 CAN1: Pitch DM-J4310 (0x013) + 双 3510/820R 摩擦轮 (0x201/0x202) */
  FDCAN_FilterTypeDef pitch_filter = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = PITCH_MST_ID, .FilterID2 = 0x7FF
  };
  FDCAN_FilterTypeDef fric_filter1 = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 1, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = FRIC_RX_ID_0, .FilterID2 = 0x7FF
  };
  FDCAN_FilterTypeDef fric_filter2 = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 2, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = FRIC_RX_ID_1, .FilterID2 = 0x7FF
  };
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &pitch_filter) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan1, &fric_filter1) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan1, &fric_filter2) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
      HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
#else
  FDCAN_FilterTypeDef motor_filter = {
    .IdType = FDCAN_STANDARD_ID, .FilterType = FDCAN_FILTER_RANGE,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
#ifdef MC02_FOUR_WHEEL_TEST
    .FilterID1 = 0x200, .FilterID2 = 0x204
#elif defined(MC02_ENABLE_MOTOR_DRIVE)
    .FilterID1 = 0x200, .FilterID2 = 0x201
#else
    .FilterID1 = 0x201, .FilterID2 = 0x204
#endif
  };
#ifdef MC02_CHASSIS
  /* 精确过滤拨弹盘 0x205 与云台 Yaw 0x000（移除冗余 0x1FF 冲突监听） */
  FDCAN_FilterTypeDef c610_filter = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 1, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO1, .FilterID1 = 0x205, .FilterID2 = 0x7FF
  };
  FDCAN_FilterTypeDef yaw_filter = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 2, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO1, .FilterID1 = 0x000, .FilterID2 = 0x7FF
  };
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &c610_filter) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan1, &yaw_filter) != HAL_OK) {
    Error_Handler();
  }

  /*CAN2接收俯仰电机和两台820R的反馈*/
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init = hfdcan1.Init;
  hfdcan2.Init.MessageRAMOffset = 256;
  hfdcan2.Init.StdFiltersNbr = 3;
  hfdcan2.Init.RxFifo0ElmtsNbr = 16;
  hfdcan2.Init.RxFifo1ElmtsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 3;
  FDCAN_FilterTypeDef pitch_filter = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 0, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = 0x000, .FilterID2 = 0x7FF
  };
  FDCAN_FilterTypeDef fric_filter1 = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 1, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = FRIC_RX_ID_0, .FilterID2 = 0x7FF
  };
  FDCAN_FilterTypeDef fric_filter2 = {
    .IdType = FDCAN_STANDARD_ID, .FilterIndex = 2, .FilterType = FDCAN_FILTER_MASK,
    .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID1 = FRIC_RX_ID_1, .FilterID2 = 0x7FF
  };
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan2, &pitch_filter) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan2, &fric_filter1) != HAL_OK ||
      HAL_FDCAN_ConfigFilter(&hfdcan2, &fric_filter2) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
      HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &motor_filter) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
      HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  uint32_t led_color = 0U;
#ifdef MC02_ENABLE_MOTOR_DRIVE
  WS2812_Ctrl(0U, 15U, 0U);
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    M3508_Update(&hfdcan1);
#if defined(MC02_FOUR_WHEEL_TEST) || defined(MC02_CHASSIS) || defined(MC02_NORTHSTAR_UPPER)
    uint32_t color = CDC_RGB_VALID_FLAG | c620_status_color;
#else
    uint32_t color = CDC_RGB_Color_HS;
#ifndef MC02_ENABLE_MOTOR_DRIVE
    if ((color & CDC_RGB_VALID_FLAG) == 0U)
    {
      color = CDC_RGB_VALID_FLAG | c620_status_color;
    }
#endif
#endif
    if ((color & CDC_RGB_VALID_FLAG) != 0U &&
        (color != led_color || hspi6.ErrorCode != HAL_SPI_ERROR_NONE) &&
        WS2812_Ctrl_Async((uint8_t)(color >> 16U), (uint8_t)(color >> 8U), (uint8_t)color))
    {
      led_color = color;
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 65;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI6_Init(void)
{

  /* USER CODE BEGIN SPI6_Init 0 */

  /* USER CODE END SPI6_Init 0 */

  /* USER CODE BEGIN SPI6_Init 1 */

  /* USER CODE END SPI6_Init 1 */
  /* SPI6 parameter configuration*/
  hspi6.Instance = SPI6;
  hspi6.Init.Mode = SPI_MODE_MASTER;
  hspi6.Init.Direction = SPI_DIRECTION_2LINES_TXONLY;
  hspi6.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi6.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi6.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi6.Init.NSS = SPI_NSS_SOFT;
  hspi6.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi6.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi6.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi6.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi6.Init.CRCPolynomial = 0x0;
  hspi6.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi6.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi6.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi6.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi6.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi6.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi6.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi6.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi6.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi6.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI6_Init 2 */

  /* USER CODE END SPI6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef power = {
    .Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, .Mode = GPIO_MODE_OUTPUT_PP,
    .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_LOW
  };
  HAL_GPIO_WritePin(GPIOC, power.Pin, GPIO_PIN_SET);
  HAL_GPIO_Init(GPIOC, &power);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
#ifdef MC02_FOUR_WHEEL_TEST
  GPIO_InitTypeDef stop_key = {
    .Pin = GPIO_PIN_15, .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP
  };
  HAL_GPIO_Init(GPIOA, &stop_key);
#endif
  /* USER CODE END MX_GPIO_Init_2 */
}

static void MX_FDCAN1_Init(void)
{
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  /* CAN1 挂载 4 轮 + 拨弹盘 + Yaw(0x7FF)，必须开启自动重传避免 0x7FF 输掉仲裁被丢包 */
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.NominalPrescaler = 3;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 5;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.MessageRAMOffset = 0;
#if defined(MC02_CHASSIS)
  hfdcan1.Init.StdFiltersNbr = 3;
  hfdcan1.Init.RxFifo1ElmtsNbr = 16;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
#elif defined(MC02_NORTHSTAR_UPPER)
  hfdcan1.Init.StdFiltersNbr = 3;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
#else
  hfdcan1.Init.StdFiltersNbr = 1;
#endif
  hfdcan1.Init.RxFifo0ElmtsNbr = 16;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
#if defined(MC02_CHASSIS) || defined(MC02_NORTHSTAR_UPPER)
  hfdcan1.Init.TxBuffersNbr = 3;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
#elif defined(MC02_ENABLE_MOTOR_DRIVE) || defined(MC02_FOUR_WHEEL_TEST)
  hfdcan1.Init.TxBuffersNbr = 1;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
#else
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 0;
#endif
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  WS2812_Ctrl_FatalBlocking(0x8CU, 0U, 0U);
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
