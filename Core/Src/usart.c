/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
/* Includes ------------------------------------------------------------------*/
#include "usart.h"
#include "rc.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE BEGIN 0 */
static uint8_t usart3_accum_buf[64];
static uint16_t usart3_accum_len = 0U;
static uint8_t usart6_accum_buf[64];
static uint16_t usart6_accum_len = 0U;

static void USART3_RxEventHandler(uint16_t size);
static void USART6_RxEventHandler(uint16_t size);

static HAL_StatusTypeDef USART_RestartToIdleDma(UART_HandleTypeDef *huart);

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart3_rx;  // USART3 DMA句柄
DMA_HandleTypeDef hdma_usart6_rx;  // USART6 DMA句柄
#define USART3_FRAME_LENGTH 32  // USART3处理数据帧
uint8_t usart3_rx_buffer[USART3_FRAME_LENGTH];  // USART3的接收缓冲区
uint8_t usart3_rx_buffer2[USART3_FRAME_LENGTH];  // USART3第二接收缓冲区(双缓冲)
volatile uint16_t usart3_rx_len = 0;  // USART3接收数据长度
volatile uint8_t usart3_rx_flag = 0;  // USART3接收完成标志
volatile uint16_t usart3_total_rx_len = 0;  // 累积接收长度（用于累积接收）
volatile uint8_t usart3_current_buffer = 0;  // 当前使用的缓冲区索引(0或1)
uint8_t usart6_rx_buffer[USART3_FRAME_LENGTH];   // USART6接收缓冲区
uint8_t usart6_rx_buffer2[USART3_FRAME_LENGTH];  // USART6第二接收缓冲区(双缓冲)
volatile uint16_t usart6_rx_len = 0;             // USART6接收数据长度
volatile uint8_t usart6_rx_flag = 0;             // USART6接收完成标志
volatile uint16_t usart6_total_rx_len = 0;       // USART6累计接收长度
volatile uint8_t usart6_current_buffer = 0;      // USART6当前缓冲区索引

// TinyF 激光测距数据（全局变量，供其他模块使用）
volatile uint16_t tinyf3_distance = 0;    // 距离（mm）
volatile uint8_t tinyf3_confidence = 0;   // 置信度（0-100）
volatile uint16_t tinyf6_distance = 0;   // USART6距离（mm）
volatile uint8_t tinyf6_confidence = 0;  // USART6置信度（0-100）

uint8_t usart1_rx_buffer[256];  // 接收缓冲区
uint16_t rx_index = 0;   // 缓冲区索引
uint8_t rx_data;         // 单字节接收变量

volatile uint32_t tinyf3_last_update_ms = 0U;
volatile uint32_t tinyf6_last_update_ms = 0U;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}
/* USART2 init function */
void MX_USART2_UART_Init(void)
{
  /* USER CODE BEGIN USART2_Init 0 */
  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */
  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 420000;  // 改为高速波特率
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  /* ReceiveToIdle DMA will enable IDLE interrupt when reception starts. */
  /* USER CODE END USART2_Init 2 */
}

/* USART3 init function */

/* USART3 init function */
void MX_USART3_UART_Init(void)
{
  /* USER CODE BEGIN USART3_Init 0 */
  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */
  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;  // 改为115200（TinyF波特率）
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */
  // 注意：IDLE中断在DMA启动后启用，移到 USART3_Start_DMA_Receive() 中
  /* USER CODE END USART3_Init 2 */
}

/* USART6 init function */
void MX_USART6_UART_Init(void)
{
  /* USER CODE BEGIN USART6_Init 0 */
  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */
  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */
  /* USER CODE END USART6_Init 2 */
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART2 GPIO Configuration - 引脚不变
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2 DMA Init - 现在USART2使用DMA */
    hdma_usart2_rx.Instance = DMA1_Stream5;  // 使用原来的DMA配置
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(uartHandle, hdmarx, hdma_usart2_rx);

    /* USART2 interrupt Init - 仍然需要中断处理DMA事件 */
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
  else if(uartHandle->Instance==USART3)
  {
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART3 GPIO Configuration - 引脚不变
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;  // 改为上拉，改善信号质量
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART3 DMA Init - 使用DMA1 Stream1 Channel4 */
    hdma_usart3_rx.Instance = DMA1_Stream1;
    hdma_usart3_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart3_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart3_rx.Init.Mode = DMA_NORMAL;
    hdma_usart3_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart3_rx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(uartHandle, hdmarx, hdma_usart3_rx);

    /* USART3 interrupt Init - 需要中断处理DMA事件 */
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    hdma_usart6_rx.Instance = DMA2_Stream1;
    hdma_usart6_rx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_rx.Init.Mode = DMA_NORMAL;
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(uartHandle, hdmarx, hdma_usart6_rx);

    HAL_NVIC_SetPriority(USART6_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PB10     ------> USART3_TX
    PB11     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10|GPIO_PIN_11);

    /* USART3 DMA DeInit */

    /* USART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
    __HAL_RCC_USART6_CLK_DISABLE();

    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_6|GPIO_PIN_7);

    HAL_NVIC_DisableIRQ(USART6_IRQn);
  }
}

/* USER CODE BEGIN 1 */
static HAL_StatusTypeDef USART_RestartToIdleDma(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status = HAL_ERROR;

    if (huart == NULL) {
        return HAL_ERROR;
    }

    (void)HAL_UART_DMAStop(huart);

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);

    huart->ErrorCode = HAL_UART_ERROR_NONE;
    huart->RxState = HAL_UART_STATE_READY;

    if (huart->Instance == USART2) {
        current_buf_idx = 0U;
        status = HAL_UARTEx_ReceiveToIdle_DMA(&huart2,
                                              elrs_rx_buffer[current_buf_idx],
                                              ELRS_FRAME_LENGTH);
        if (status == HAL_OK) {
            __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
        }
    } else if (huart->Instance == USART3) {
        usart3_current_buffer = 0U;
        usart3_accum_len = 0U;
        usart3_total_rx_len = 0U;
        usart3_rx_flag = 0U;
        memset(usart3_rx_buffer, 0, USART3_FRAME_LENGTH);
        memset(usart3_rx_buffer2, 0, USART3_FRAME_LENGTH);
        memset(usart3_accum_buf, 0, sizeof(usart3_accum_buf));

        status = HAL_UARTEx_ReceiveToIdle_DMA(&huart3,
                                              usart3_rx_buffer,
                                              USART3_FRAME_LENGTH);
        if (status == HAL_OK) {
            __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
        }
    } else if (huart->Instance == USART6) {
        usart6_current_buffer = 0U;
        usart6_accum_len = 0U;
        usart6_total_rx_len = 0U;
        usart6_rx_flag = 0U;
        memset(usart6_rx_buffer, 0, USART3_FRAME_LENGTH);
        memset(usart6_rx_buffer2, 0, USART3_FRAME_LENGTH);
        memset(usart6_accum_buf, 0, sizeof(usart6_accum_buf));

        status = HAL_UARTEx_ReceiveToIdle_DMA(&huart6,
                                              usart6_rx_buffer,
                                              USART3_FRAME_LENGTH);
        if (status == HAL_OK) {
            __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
        }
    }

    return status;
}

int fputc(int ch ,FILE *f)
{
    HAL_UART_Transmit(&huart1,(uint8_t *)&ch,1,0xFFFF);
    return ch;
}
//串口1中断
// 接收完成回调函数
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 保存接收到的数据
        if (rx_index < sizeof(usart1_rx_buffer))
        {
            usart1_rx_buffer[rx_index++] = rx_data;
            
            // 如果收到回车或缓冲区满，处理数据
            if (rx_data == '\n' || rx_data == '\r' || rx_index >= sizeof(usart1_rx_buffer))
            {
                ProcessReceivedData();
            }
        }
        
        // 重新启动接收中断
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}

// 处理接收到的数据
void ProcessReceivedData(void)
{
    if (rx_index > 0)
    {
        // 在数据末尾添加结束符
        if (rx_index < sizeof(usart1_rx_buffer))
            usart1_rx_buffer[rx_index] = '\0';

        // 打印接收到的数据（可选）
        HAL_UART_Transmit(&huart1, (uint8_t *)"Received: ", 10, 100);
        HAL_UART_Transmit(&huart1, usart1_rx_buffer, rx_index, 1000);

        // 处理逻辑
        // ... 您的应用代码

        // 重置缓冲区
        rx_index = 0;
    }
}

// USART3 启动DMA接收（需要在main.c或初始化后调用）
void USART3_Start_DMA_Receive(void)
{
    usart3_current_buffer = 0U;
    usart3_accum_len = 0U;
    usart3_total_rx_len = 0U;
    usart3_rx_flag = 0U;

    memset(usart3_rx_buffer, 0, USART3_FRAME_LENGTH);
    memset(usart3_rx_buffer2, 0, USART3_FRAME_LENGTH);
    memset(usart3_accum_buf, 0, sizeof(usart3_accum_buf));

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, usart3_rx_buffer, USART3_FRAME_LENGTH) != HAL_OK) {
        return;
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
}

// USART6 启动DMA接收（PC6/PC7，仿照USART3）
void USART6_Start_DMA_Receive(void)
{
    usart6_current_buffer = 0U;
    usart6_accum_len = 0U;
    usart6_total_rx_len = 0U;
    usart6_rx_flag = 0U;

    memset(usart6_rx_buffer, 0, USART3_FRAME_LENGTH);
    memset(usart6_rx_buffer2, 0, USART3_FRAME_LENGTH);
    memset(usart6_accum_buf, 0, sizeof(usart6_accum_buf));

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, usart6_rx_buffer, USART3_FRAME_LENGTH) != HAL_OK) {
        return;
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
}

static void USART3_RxEventHandler(uint16_t size)
{
    uint8_t *current_dma_buf = (usart3_current_buffer == 0U) ? usart3_rx_buffer : usart3_rx_buffer2;

    usart3_rx_len = size;
    usart3_rx_flag = 1U;

    if ((size > 0U) && (size <= USART3_FRAME_LENGTH)) {
        if (!((size == 1U) && (usart3_accum_len == 0U) &&
              (current_dma_buf[0] >= '0') && (current_dma_buf[0] <= '9'))) {
            if ((usart3_accum_len + size) <= sizeof(usart3_accum_buf)) {
                memcpy(&usart3_accum_buf[usart3_accum_len], current_dma_buf, size);
                usart3_accum_len += size;
            } else {
                usart3_accum_len = 0U;
                memset(usart3_accum_buf, 0, sizeof(usart3_accum_buf));
            }
        }
    }

    uint16_t newline_pos = 0xFFFFU;
    for (uint16_t i = 0U; i < usart3_accum_len; i++) {
        if (usart3_accum_buf[i] == 0x0AU) {
            newline_pos = i;
            break;
        }
    }

    if (newline_pos != 0xFFFFU) {
        TinyF_Parse_Frame(usart3_accum_buf, usart3_accum_len);

        uint16_t remaining_len = usart3_accum_len - newline_pos - 1U;
        if (remaining_len > 0U) {
            memmove(usart3_accum_buf, &usart3_accum_buf[newline_pos + 1U], remaining_len);
        }
        usart3_accum_len = remaining_len;
    }

    usart3_total_rx_len = usart3_accum_len;

    usart3_current_buffer ^= 1U;
    uint8_t *next_dma_buf = (usart3_current_buffer == 0U) ? usart3_rx_buffer : usart3_rx_buffer2;
    memset(next_dma_buf, 0, USART3_FRAME_LENGTH);

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, next_dma_buf, USART3_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
        return;
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
}

static void USART6_RxEventHandler(uint16_t size)
{
    uint8_t *current_dma_buf = (usart6_current_buffer == 0U) ? usart6_rx_buffer : usart6_rx_buffer2;

    usart6_rx_len = size;
    usart6_rx_flag = 1U;

    if ((size > 0U) && (size <= USART3_FRAME_LENGTH)) {
        if (!((size == 1U) && (usart6_accum_len == 0U) &&
              (current_dma_buf[0] >= '0') && (current_dma_buf[0] <= '9'))) {
            if ((usart6_accum_len + size) <= sizeof(usart6_accum_buf)) {
                memcpy(&usart6_accum_buf[usart6_accum_len], current_dma_buf, size);
                usart6_accum_len += size;
            } else {
                usart6_accum_len = 0U;
                memset(usart6_accum_buf, 0, sizeof(usart6_accum_buf));
            }
        }
    }

    uint16_t newline_pos = 0xFFFFU;
    for (uint16_t i = 0U; i < usart6_accum_len; i++) {
        if (usart6_accum_buf[i] == 0x0AU) {
            newline_pos = i;
            break;
        }
    }

    if (newline_pos != 0xFFFFU) {
        TinyF6_Parse_Frame(usart6_accum_buf, usart6_accum_len);

        uint16_t remaining_len = usart6_accum_len - newline_pos - 1U;
        if (remaining_len > 0U) {
            memmove(usart6_accum_buf, &usart6_accum_buf[newline_pos + 1U], remaining_len);
        }
        usart6_accum_len = remaining_len;
    }

    usart6_total_rx_len = usart6_accum_len;

    usart6_current_buffer ^= 1U;
    uint8_t *next_dma_buf = (usart6_current_buffer == 0U) ? usart6_rx_buffer : usart6_rx_buffer2;
    memset(next_dma_buf, 0, USART3_FRAME_LENGTH);

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, next_dma_buf, USART3_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
        return;
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    HAL_UART_RxEventTypeTypeDef event_type = HAL_UARTEx_GetRxEventType(huart);
    if (event_type == HAL_UART_RXEVENT_HT) {
        return;
    }

    if (huart->Instance == USART2) {
        ELRS_UART2_RxEventHandler(Size);
    } else if (huart->Instance == USART3) {
        USART3_RxEventHandler(Size);
    } else if (huart->Instance == USART6) {
        USART6_RxEventHandler(Size);
    }
}

/*
 * USART2 (ELRS) 错误恢复：
 * 当 DMA 接收遇到 ORE/FE/NE 等错误时，HAL 会中止当前接收流程。
 * 这里做最小恢复处理：清错误标志并重新启动 ReceiveToIdle DMA。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    /* USART2/3/6 use ReceiveToIdle DMA; restart after HAL stops reception. */
    if ((huart->Instance == USART2) ||
        (huart->Instance == USART3) ||
        (huart->Instance == USART6)) {
        (void)USART_RestartToIdleDma(huart);
    }
}

// USART3 重新初始化并改变波特率（用于测试不同波特率）
void USART3_ReInit_BaudRate(uint32_t baudrate)
{
    HAL_UART_DeInit(&huart3);
    huart3.Init.BaudRate = baudrate;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
    }
    else
    {
        // 重新启动DMA
        USART3_Start_DMA_Receive();
    }
}

// 测试：手动读取 USART3 寄存器状态
void USART3_Test_Rx_Pin(void)
{
    // 检查 DMA 计数器
    uint32_t dma_cnt = __HAL_DMA_GET_COUNTER(&hdma_usart3_rx);
    (void)dma_cnt;

    // 检查 USART3 状态
    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    }

    (void)__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE);

    // 手动读取一次（测试是否有数据）
    uint8_t test_byte;
    if (HAL_UART_Receive(&huart3, &test_byte, 1, 10) == HAL_OK)
    {
        (void)test_byte;
    }
}

// TinyF laser rangefinder data parse function (for DMA batch receive)
void TinyF_Parse_Frame(uint8_t *data, uint16_t len)
{
    // Find frame header (space 0x20)
    uint8_t header_pos = 0;
    while (header_pos < len && data[header_pos] != 0x20) {
        header_pos++;
    }

    if (header_pos >= len) {
        return;  // Frame header not found
    }

    // Find comma
    uint8_t comma_pos = header_pos + 1;
    while (comma_pos < len && data[comma_pos] != 0x2C) {
        comma_pos++;
    }

    if (comma_pos >= len) {
        return;  // Comma not found
    }

    // Find newline
    uint8_t newline_pos = comma_pos + 2;
    while (newline_pos < len && data[newline_pos] != 0x0A) {
        newline_pos++;
    }

    if (newline_pos >= len) {
        return;  // Newline not found
    }

    // Extract distance value
    uint8_t dist_len = comma_pos - header_pos - 1;
    if (dist_len > 5) dist_len = 5;  // Prevent overflow

    char dist_str[6] = {0};
    memcpy(dist_str, &data[header_pos + 1], dist_len);
    dist_str[dist_len] = '\0';

    // Extract confidence (skip space after comma automatically)
    uint8_t conf_start = comma_pos + 1;  // Start after comma
    // Skip possible spaces
    while (conf_start < newline_pos && data[conf_start] == 0x20) {
        conf_start++;
    }
    uint8_t conf_len = newline_pos - conf_start;
    if (conf_len > 3) conf_len = 3;

    char conf_str[4] = {0};
    memcpy(conf_str, &data[conf_start], conf_len);
    conf_str[conf_len] = '\0';

    tinyf3_distance = (uint16_t)atoi(dist_str);
    tinyf3_confidence = (uint8_t)atoi(conf_str);
    tinyf3_last_update_ms = HAL_GetTick();
}

void TinyF6_Parse_Frame(uint8_t *data, uint16_t len)
{
    uint8_t header_pos = 0;
    while (header_pos < len && data[header_pos] != 0x20) {
        header_pos++;
    }

    if (header_pos >= len) {
        return;
    }

    uint8_t comma_pos = header_pos + 1;
    while (comma_pos < len && data[comma_pos] != 0x2C) {
        comma_pos++;
    }

    if (comma_pos >= len) {
        return;
    }

    uint8_t newline_pos = comma_pos + 2;
    while (newline_pos < len && data[newline_pos] != 0x0A) {
        newline_pos++;
    }

    if (newline_pos >= len) {
        return;
    }

    uint8_t dist_len = comma_pos - header_pos - 1;
    if (dist_len > 5) dist_len = 5;

    char dist_str[6] = {0};
    memcpy(dist_str, &data[header_pos + 1], dist_len);
    dist_str[dist_len] = '\0';

    uint8_t conf_start = comma_pos + 1;
    while (conf_start < newline_pos && data[conf_start] == 0x20) {
        conf_start++;
    }
    uint8_t conf_len = newline_pos - conf_start;
    if (conf_len > 3) conf_len = 3;

    char conf_str[4] = {0};
    memcpy(conf_str, &data[conf_start], conf_len);
    conf_str[conf_len] = '\0';

    tinyf6_distance = (uint16_t)atoi(dist_str);
    tinyf6_confidence = (uint8_t)atoi(conf_str);
    tinyf6_last_update_ms = HAL_GetTick();
}
/* USER CODE END 1 */
/* USER CODE END 1 */
