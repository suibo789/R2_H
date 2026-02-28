/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
#include "can.h"
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;  // 添加CAN2句柄定义

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = ENABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
//  if (HAL_CAN_Init(&hcan1) != HAL_OK)
//  {
//    Error_Handler();
//  }
  HAL_CAN_Init(&hcan1);
  /* USER CODE BEGIN CAN1_Init 2 */
CAN_FilterTypeDef sFilterConfig;

// 配置过滤器：接收所有标准ID（与标准库逻辑一致）
sFilterConfig.FilterBank = 0;                     // 过滤器组0（单CAN可从0开始）
sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK; // 掩码模式
sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;// 32位过滤器
sFilterConfig.FilterIdHigh = 0x0000;              // 过滤器ID高8位（无特定ID限制）
sFilterConfig.FilterIdLow = 0x0000;               // 过滤器ID低8位
sFilterConfig.FilterMaskIdHigh = 0x0000;          // 掩码高8位（全0表示不限制）
sFilterConfig.FilterMaskIdLow = 0x0000;           // 掩码低8位
sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;// 匹配消息放入FIFO0
sFilterConfig.FilterActivation = ENABLE;          // 使能过滤器
sFilterConfig.SlaveStartFilterBank = 14;          // 从CAN过滤器起始组（单CAN忽略）

//if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
//{
//  Error_Handler();
//}
//if (HAL_CAN_Start(&hcan1) != HAL_OK)
//{
//  Error_Handler();
//}
//if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
//{
//  Error_Handler();
//}
HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig);
HAL_CAN_Start(&hcan1);
HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  /* USER CODE END CAN1_Init 2 */

}

/* CAN2 init function */
void MX_CAN2_Init(void)
{
  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;
  hcan2.Init.AutoWakeUp = ENABLE;
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
//  if (HAL_CAN_Init(&hcan2) != HAL_OK)
//  {
//    Error_Handler();
//  }
  HAL_CAN_Init(&hcan2);
  /* USER CODE BEGIN CAN2_Init 2 */
  CAN_FilterTypeDef sFilterConfig;

  // 配置CAN2过滤器
  sFilterConfig.FilterBank = 14;                    // CAN2使用过滤器组14-27
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig.FilterIdHigh = 0x0000;
  sFilterConfig.FilterIdLow = 0x0000;
  sFilterConfig.FilterMaskIdHigh = 0x0000;
  sFilterConfig.FilterMaskIdLow = 0x0000;
  sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  sFilterConfig.FilterActivation = ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;          // CAN2从14开始

//  if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  
//  if (HAL_CAN_Start(&hcan2) != HAL_OK)
//  {
//    Error_Handler();
//  }
//  
//  if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
//  {
//    Error_Handler();
//  }
HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig);
HAL_CAN_Start(&hcan2);
HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  /* USER CODE END CAN2_Init 2 */
}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  
  if(canHandle->Instance==CAN1)
  {
    /* CAN1时钟使能 */
    __HAL_RCC_CAN1_CLK_ENABLE();
	__HAL_RCC_CAN2_CLK_ENABLE();  // keep CAN2 clock on (CAN1 shares filters)
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* CAN1中断初始化 */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  }
  else if(canHandle->Instance==CAN2)  // 添加CAN2的MSP初始化
  {
    /* CAN2时钟使能 - 注意：CAN2与CAN1共享时钟 */
    __HAL_RCC_CAN1_CLK_ENABLE();  // CAN2 shares CAN1 clock tree
    __HAL_RCC_CAN2_CLK_ENABLE();  // enable CAN2 peripheral clock

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN2 GPIO Configuration
    PB12     ------> CAN2_RX
    PB13     ------> CAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* CAN2中断初始化 */
    HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
  }
}




void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11|GPIO_PIN_12);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }else if(canHandle->Instance==CAN2)  // 添加CAN2的MSP去初始化
	{
		/* 外设时钟禁用 */
		__HAL_RCC_CAN1_CLK_DISABLE();

		/**CAN2 GPIO Configuration
		PB12     ------> CAN2_RX
		PB13     ------> CAN2_TX
		*/
		HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12|GPIO_PIN_13);

		/* CAN2中断禁用 */
		HAL_NVIC_DisableIRQ(CAN2_RX0_IRQn);
	}
}

/* USER CODE BEGIN 1 */
//测试函数
// 详细的CAN状态检查函数
void Simple_CAN_Check(void) {
    printf("CAN1状态: %d, 错误: 0x%X, 空闲邮箱: %d\n", 
           HAL_CAN_GetState(&hcan1),
           HAL_CAN_GetError(&hcan1),
           HAL_CAN_GetTxMailboxesFreeLevel(&hcan1));
    
    printf("CAN2状态: %d, 错误: 0x%X, 空闲邮箱: %d\n", 
           HAL_CAN_GetState(&hcan2),
           HAL_CAN_GetError(&hcan2),
           HAL_CAN_GetTxMailboxesFreeLevel(&hcan2));
}
/* USER CODE END 1 */
