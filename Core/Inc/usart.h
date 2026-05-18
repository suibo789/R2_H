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
extern UART_HandleTypeDef huart6;

#define USART2_FRAME_LENGTH 32

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_usart6_rx;

extern uint8_t usart2_rx_buffer[USART2_FRAME_LENGTH];

extern uint8_t usart3_rx_buffer[32];
extern uint8_t usart3_rx_buffer2[32];
extern volatile uint16_t usart3_rx_len;
extern volatile uint8_t usart3_rx_flag;
extern volatile uint16_t usart3_total_rx_len;
extern volatile uint8_t usart3_current_buffer;

extern uint8_t usart6_rx_buffer[32];
extern uint8_t usart6_rx_buffer2[32];
extern volatile uint16_t usart6_rx_len;
extern volatile uint8_t usart6_rx_flag;
extern volatile uint16_t usart6_total_rx_len;
extern volatile uint8_t usart6_current_buffer;

extern volatile uint16_t tinyf3_distance;
extern volatile uint8_t tinyf3_confidence;
extern volatile uint32_t tinyf3_last_update_ms;
extern volatile uint16_t tinyf6_distance;
extern volatile uint8_t tinyf6_confidence;
extern volatile uint32_t tinyf6_last_update_ms;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);
void MX_USART6_UART_Init(void);

void ProcessReceivedData(void);

void USART3_Start_DMA_Receive(void);
void USART6_Start_DMA_Receive(void);

void USART3_ReInit_BaudRate(uint32_t baudrate);
void USART3_Test_Rx_Pin(void);

void TinyF_Parse_Frame(uint8_t *data, uint16_t len);
void TinyF6_Parse_Frame(uint8_t *data, uint16_t len);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
