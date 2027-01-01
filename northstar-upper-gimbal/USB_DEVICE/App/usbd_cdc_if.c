/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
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
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include <string.h>
#if defined(MC02_CHASSIS) || defined(MC02_NORTHSTAR_UPPER)
#include "vision_comm.h"
#endif
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
#define CDC_RGB_FRAME_HEADER 0xA5U
#define CDC_RGB_FRAME_SIZE   6U
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */

/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
static uint8_t cdc_line_coding[7] = {0x00U, 0x10U, 0x0EU, 0x00U, 0U, 0U, 8U};
#if !defined(MC02_FOUR_WHEEL_TEST) && !defined(MC02_CHASSIS) && !defined(MC02_NORTHSTAR_UPPER)
static uint8_t cdc_rgb_frame[CDC_RGB_FRAME_SIZE];
static uint8_t cdc_rgb_frame_length;
#endif
/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceHS;

/* USER CODE BEGIN EXPORTED_VARIABLES */
#if !defined(MC02_FOUR_WHEEL_TEST) && !defined(MC02_CHASSIS) && !defined(MC02_NORTHSTAR_UPPER)
volatile uint32_t CDC_RGB_Color_HS = 0U;
#endif
/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitCplt_HS
};

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes the CDC media low layer over the USB HS IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_HS(void)
{
  /* USER CODE BEGIN 8 */
#if !defined(MC02_FOUR_WHEEL_TEST) && !defined(MC02_CHASSIS) && !defined(MC02_NORTHSTAR_UPPER)
  cdc_rgb_frame_length = 0U;
#endif
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  return (USBD_OK);
  /* USER CODE END 8 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @param  None
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_HS(void)
{
  /* USER CODE BEGIN 9 */
#if !defined(MC02_FOUR_WHEEL_TEST) && !defined(MC02_CHASSIS) && !defined(MC02_NORTHSTAR_UPPER)
  cdc_rgb_frame_length = 0U;
#endif
  return (USBD_OK);
  /* USER CODE END 9 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 10 */
  switch(cmd)
  {
  case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

  case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

  case CDC_SET_COMM_FEATURE:

    break;

  case CDC_GET_COMM_FEATURE:

    break;

  case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
  case CDC_SET_LINE_CODING:
    if (pbuf != NULL && length >= sizeof(cdc_line_coding)) {
      memcpy(cdc_line_coding, pbuf, sizeof(cdc_line_coding));
    }
    break;

  case CDC_GET_LINE_CODING:
    if (pbuf != NULL && length >= sizeof(cdc_line_coding)) {
      memcpy(pbuf, cdc_line_coding, sizeof(cdc_line_coding));
    }
    break;

  case CDC_SET_CONTROL_LINE_STATE:

    break;

  case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 10 */
}

/**
  * @brief Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAILL
  */
static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 11 */
#if defined(MC02_CHASSIS) || defined(MC02_NORTHSTAR_UPPER)
  Vision_OnUsbRxBytes(Buf, *Len);
#elif !defined(MC02_FOUR_WHEEL_TEST)
  for (uint32_t i = 0U; i < *Len; i++)
  {
    if (cdc_rgb_frame_length == 0U && Buf[i] != CDC_RGB_FRAME_HEADER)
    {
      continue;
    }

    cdc_rgb_frame[cdc_rgb_frame_length++] = Buf[i];
    if (cdc_rgb_frame_length < CDC_RGB_FRAME_SIZE)
    {
      continue;
    }

    uint16_t crc = 0xFFFFU;
    for (uint8_t j = 0U; j < CDC_RGB_FRAME_SIZE - 2U; j++)
    {
      crc ^= cdc_rgb_frame[j];
      for (uint8_t bit = 0U; bit < 8U; bit++)
      {
        crc = (crc & 1U) ? (uint16_t)((crc >> 1U) ^ 0xA001U) :
                          (uint16_t)(crc >> 1U);
      }
    }

    uint16_t received_crc = (uint16_t)cdc_rgb_frame[4] |
                            ((uint16_t)cdc_rgb_frame[5] << 8U);
    if (crc == received_crc)
    {
      CDC_RGB_Color_HS = CDC_RGB_VALID_FLAG |
                         ((uint32_t)cdc_rgb_frame[1] << 16U) |
                         ((uint32_t)cdc_rgb_frame[2] << 8U) |
                         (uint32_t)cdc_rgb_frame[3];
      cdc_rgb_frame_length = 0U;
    }
    else
    {
      uint8_t next_header = 1U;
      while (next_header < CDC_RGB_FRAME_SIZE &&
             cdc_rgb_frame[next_header] != CDC_RGB_FRAME_HEADER)
      {
        next_header++;
      }
      cdc_rgb_frame_length = CDC_RGB_FRAME_SIZE - next_header;
      for (uint8_t j = 0U; j < cdc_rgb_frame_length; j++)
      {
        cdc_rgb_frame[j] = cdc_rgb_frame[next_header + j];
      }
    }
  }
#else
  (void)Len;
#endif

  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceHS);
  return (USBD_OK);
  /* USER CODE END 11 */
}

/**
  * @brief  Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_HS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 12 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;
  if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || hcdc == NULL || Buf == NULL) {
    return USBD_FAIL;
  }
  if (hcdc->TxState != 0U) {
    return USBD_BUSY;
  }
  result = USBD_CDC_SetTxBuffer(&hUsbDeviceHS, Buf, Len);
  if (result == USBD_OK) {
    result = USBD_CDC_TransmitPacket(&hUsbDeviceHS);
  }
  /* USER CODE END 12 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_HS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_HS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 14 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 14 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
