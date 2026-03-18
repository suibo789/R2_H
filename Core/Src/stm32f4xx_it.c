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
extern DMA_HandleTypeDef hdma_usart3_rx;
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
extern uint8_t usart3_rx_buffer[32];  // USART3接收缓冲区
extern volatile uint16_t usart3_rx_len;  // USART3接收数据长度
extern volatile uint8_t usart3_rx_flag;  // USART3接收完成标志
extern volatile uint16_t usart3_total_rx_len;  // USART3累积接收长度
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
void DMA1_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream1_IRQn 0 */

  /* USER CODE END DMA1_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart3_rx);
  /* USER CODE BEGIN DMA1_Stream1_IRQn 1 */

  /* USER CODE END DMA1_Stream1_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream5 global interrupt.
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
    // DMA + Idle interrupt handler
    static uint16_t usart3_total_len = 0;  // Accumulated receive length
    static uint8_t usart3_accum_buf[64];   // Accumulation buffer (larger)

    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE) != RESET) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart3);  // Clear IDLE flag

        // Stop DMA transfer
        HAL_UART_DMAStop(&huart3);

        // Calculate received data length
        uint32_t dma_counter = __HAL_DMA_GET_COUNTER(&hdma_usart3_rx);
        uint16_t this_rx_len = 32 - dma_counter;  // USART3_FRAME_LENGTH = 32

        // Get current buffer
        uint8_t *current_dma_buf = (usart3_current_buffer == 0) ? usart3_rx_buffer : usart3_rx_buffer2;

        if (this_rx_len > 0) {
            // Check if this is an orphaned single digit (from previous frame)
            // Pattern: single digit '0'-'9' at position 0, accumulated length was 0
            if (this_rx_len == 1 && usart3_total_len == 0 &&
                current_dma_buf[0] >= '0' && current_dma_buf[0] <= '9') {
                // Don't add to accumulation buffer, just ignore
            } else if (usart3_total_len + this_rx_len <= 64) {
                // Copy to accumulation buffer
                memcpy(&usart3_accum_buf[usart3_total_len], current_dma_buf, this_rx_len);
                usart3_total_len += this_rx_len;
            } else {
                // Accumulation buffer overflow, reset
                usart3_total_len = 0;
                memset(usart3_accum_buf, 0, 64);
            }
        }

        // Check if newline received (data frame end)
        uint8_t frame_complete = 0;
        uint16_t newline_pos = 0xFFFF;
        for (uint16_t i = 0; i < usart3_total_len; i++) {
            if (usart3_accum_buf[i] == 0x0A) {  // Found newline
                frame_complete = 1;
                newline_pos = i;
                break;
            }
        }

        // If complete frame received, parse and reset accumulation buffer
        if (frame_complete) {
            TinyF_Parse_Frame(usart3_accum_buf, usart3_total_len);

            // Keep only data after the newline (handle cross-frame data)
            uint16_t remaining_len = usart3_total_len - newline_pos - 1;
            if (remaining_len > 0) {
                // Move remaining data to buffer start
                memmove(usart3_accum_buf, &usart3_accum_buf[newline_pos + 1], remaining_len);
                usart3_total_len = remaining_len;
            } else {
                usart3_total_len = 0;
            }
        }

        // Restart DMA receive with double buffer
        // Switch to next buffer
        usart3_current_buffer ^= 1;  // Toggle between 0 and 1
        uint8_t *next_dma_buf = (usart3_current_buffer == 0) ? usart3_rx_buffer : usart3_rx_buffer2;

        // Step 1: Disable USART DMA request first
        CLEAR_BIT(huart3.Instance->CR3, USART_CR3_DMAR);

        // Step 2: Disable DMA
        __HAL_DMA_DISABLE(&hdma_usart3_rx);

        // Step 3: Clear DMA flags
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, __HAL_DMA_GET_TE_FLAG_INDEX(&hdma_usart3_rx));
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, __HAL_DMA_GET_TC_FLAG_INDEX(&hdma_usart3_rx));
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, __HAL_DMA_GET_HT_FLAG_INDEX(&hdma_usart3_rx));
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, __HAL_DMA_GET_DME_FLAG_INDEX(&hdma_usart3_rx));
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, __HAL_DMA_GET_FE_FLAG_INDEX(&hdma_usart3_rx));

        // Step 4: Wait for DMA to be fully disabled (check EN bit)
        uint32_t timeout = 1000;
        while ((hdma_usart3_rx.Instance->CR & DMA_SxCR_EN) && (timeout-- > 0));

        // Step 5: Clear the next buffer before use
        memset(next_dma_buf, 0, 32);

        // Step 6: Reconfigure DMA registers
        hdma_usart3_rx.Instance->PAR = (uint32_t)&huart3.Instance->DR;
        hdma_usart3_rx.Instance->M0AR = (uint32_t)next_dma_buf;
        hdma_usart3_rx.Instance->NDTR = 32;

        // Step 7: Re-enable DMA
        __HAL_DMA_ENABLE(&hdma_usart3_rx);

        // Step 8: Enable USART3 DMA request
        SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR);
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
