/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "main.h"
#include "stm32f4xx_it.h"
#include "stm32f4xx_hal_uart.h"  // ����UART��غ궨��
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rc.h"
#include <stdio.h>
#include <string.h> 
#include "usart.h"
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim6;
 int16_t target_angle; 
 extern TIM_HandleTypeDef htim2;  // 添加TIM2句柄外部声明


/* USER CODE BEGIN EV */
uint8_t usart2_rx_buf[16] = {0};  // ���ջ��������㹻��"6000\n"��
uint8_t usart2_rx_idx = 0;       // ��������
volatile uint8_t usart2_rx_dma_flag = 0; 
extern uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];
extern volatile uint8_t current_buf_idx;
extern void ELRSDataProcess(const uint8_t *rdata);
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 stream1 global interrupt.
  */
void DMA1_Stream5_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream5_IRQn 0 */

  /* USER CODE END DMA1_Stream5_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
  /* USER CODE BEGIN DMA1_Stream5_IRQn 1 */

  /* USER CODE END DMA1_Stream5_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX0 interrupts.
  */
void CAN2_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX0_IRQn 0 */

  /* USER CODE END CAN2_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX0_IRQn 1 */

  /* USER CODE END CAN2_RX0_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
    /* USER CODE BEGIN USART2_IRQn 0 */
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) != RESET) {
//		 printf("IDLE中断触发\n");  // 调试输出
		
		
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);  // 清除IDLE标志
        
        // 停止当前DMA传输，避免数据覆盖
        HAL_UART_DMAStop(&huart2);
        
        // 计算当前缓冲区接收长度
        uint32_t dma_counter = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
        uint32_t received_len = ELRS_FRAME_LENGTH - dma_counter;
        
//		printf("DMA: %u, len: %u\n", dma_counter, received_len);
		
        // 校验长度并处理当前缓冲区数据（使用current_buf_idx指向的缓冲区）
        if (received_len > 4 && received_len <= ELRS_FRAME_LENGTH) {
//			printf("changshi len: %u\n", received_len);
            ELRSDataProcess(elrs_rx_buffer[current_buf_idx]);
        } else {
            printf("数据长度无效: %u (期望4-%d)\n", received_len, ELRS_FRAME_LENGTH);
        }
        
        // 切换缓冲区索引（0 <-> 1）
        current_buf_idx ^= 1;
        
        // 启动DMA接收到新的缓冲区
        HAL_UART_Receive_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH);
//		if (HAL_UART_Receive_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
//            printf("DMA接收启动失败!\n");
//        } else {
//            printf("DMA重新启动成功\n");
//        }
	}
    /* USER CODE END USART2_IRQn 0 */
    
    HAL_UART_IRQHandler(&huart2);
}


//void USART2_IRQHandler(void)
//{
//    static uint32_t idle_count = 0;
//    static uint8_t last_valid_idx = 0;
//    
//    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) != RESET) {
//        idle_count++;
//        
//        if (idle_count <= 20) {
//            printf("[IDLE#%u] IDLE中断触发\n", idle_count);
//        }
//        
//        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
//        
//        // 停止DMA
//        HAL_UART_DMAStop(&huart2);
//        
//        // 计算接收长度
//        uint32_t dma_counter = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
//        uint32_t received_len = ELRS_FRAME_LENGTH - dma_counter;
//        
//        if (idle_count <= 20) {
//            printf("[IDLE#%u] 接收长度: %u, 当前缓冲区: %u\n", 
//                   idle_count, received_len, current_buf_idx);
//        }
//        
//        // 重要：处理的是前一个缓冲区（已经接收完成的）
//        // current_buf_idx^1 是已经接收完成的缓冲区
//        uint8_t completed_buf_idx = current_buf_idx ^ 1;
//        
//        // 只处理长度正确的帧
//        if (received_len == 26) {  // CRSF帧固定26字节
//            if (idle_count <= 20) {
//                printf("[IDLE#%u] 处理缓冲区 %u 的数据\n", 
//                       idle_count, completed_buf_idx);
//                
//                // 打印前几个字节验证
//                for (int i = 0; i < 4; i++) {
//                    printf("数据[%d]: 0x%02X\n", i, 
//                           elrs_rx_buffer[completed_buf_idx][i]);
//                }
//            }
//            
//            // 处理已经完成的缓冲区
//            ELRSDataProcess(elrs_rx_buffer[completed_buf_idx]);
//        } else {
//            if (idle_count <= 20) {
//                printf("[IDLE#%u] 长度错误，忽略\n", idle_count);
//            }
//        }
//        
//        // 重要：当前缓冲区已经损坏（被DMA部分写入），
//        // 所以直接重新使用它作为下一次接收的缓冲区
//        
//        // 重新启动DMA接收，使用当前索引的缓冲区
//        if (HAL_UART_Receive_DMA(&huart2, elrs_rx_buffer[current_buf_idx], 
//                                 ELRS_FRAME_LENGTH) != HAL_OK) {
//            printf("[IDLE#%u] DMA重启失败\n", idle_count);
//        }
//        
//        if (idle_count <= 20) {
//            printf("[IDLE#%u] DMA重启完成，使用缓冲区 %u\n", 
//                   idle_count, current_buf_idx);
//        }
//    }
//    
//    HAL_UART_IRQHandler(&huart2);
//}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
    /* USER CODE BEGIN USART3_IRQn 0 */
    // 基本的RXNE中断处理，防止中断挂起
    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE) != RESET) {
        uint8_t temp;
        HAL_UART_Receive(&huart3, &temp, 1, 0);  // 读取并丢弃数据
    }
    /* USER CODE END USART3_IRQn 0 */
    HAL_UART_IRQHandler(&huart3);
    /* USER CODE BEGIN USART3_IRQn 1 */

    /* USER CODE END USART3_IRQn 1 */
}
/**
  * @brief This function handles TIM6 global interrupt, DAC1 and DAC2 underrun error interrupts.
  */
void TIM6_DAC_IRQHandler(void)
{
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
}
/* USER CODE BEGIN 1 */
// 在 stm32f4xx_it.c 中的 TIM2_IRQHandler 添加
void TIM2_IRQHandler(void)
{
    /* USER CODE BEGIN TIM2_IRQn 0 */
    // 添加W5500定时器处理
    extern unsigned int Timer2_Counter;
    extern unsigned int W5500_Send_Delay_Counter;
    
    if(__HAL_TIM_GET_FLAG(&htim2, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
        Timer2_Counter++;
        W5500_Send_Delay_Counter++;
    }
    /* USER CODE END TIM2_IRQn 0 */
    
    HAL_TIM_IRQHandler(&htim2);  // 保持原来的HAL库处理
    /* USER CODE BEGIN TIM2_IRQn 1 */
    
    /* USER CODE END TIM2_IRQn 1 */
}
/* USER CODE END 1 */
