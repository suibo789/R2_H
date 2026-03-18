/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart2;

extern UART_HandleTypeDef huart3;
#define USART2_FRAME_LENGTH 32  // 与usart.c中定义一致，根据需求调整
extern DMA_HandleTypeDef hdma_usart2_rx;  // 声明DMA句柄
extern DMA_HandleTypeDef hdma_usart3_rx;  // 声明USART3的DMA句柄
extern uint8_t usart2_rx_buffer[USART2_FRAME_LENGTH];  // 声明接收缓冲区
extern uint8_t usart3_rx_buffer[32];  // USART3接收缓冲区
extern uint8_t usart3_rx_buffer2[32];  // USART3第二接收缓冲区(双缓冲)
extern volatile uint16_t usart3_rx_len;  // USART3接收数据长度
extern volatile uint8_t usart3_rx_flag;  // USART3接收完成标志
extern volatile uint16_t usart3_total_rx_len;  // USART3累积接收长度
extern volatile uint8_t usart3_current_buffer;  // 当前使用的缓冲区索引(0或1)
extern volatile uint16_t tinyf_distance;       // TinyF距离（mm）
extern volatile uint8_t tinyf_confidence;      // TinyF置信度（0-100）

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);
void ProcessReceivedData(void);
void USART3_Start_DMA_Receive(void);
void USART3_ReInit_BaudRate(uint32_t baudrate);
void USART3_Test_Rx_Pin(void);
void TinyF_Parse_Frame(uint8_t *data, uint16_t len);
/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

