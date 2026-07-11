/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   This file provides code for the configuration
  *          of the I2C instances.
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
#include "i2c.h"
#include "usart.h"
#include <stdio.h>
/* USER CODE BEGIN 0 */
#define  OFFSET 600
#define XGZP6847_ADDR              (0x6D << 1)
#define XGZP6847_REG_CMD           0x30U
#define XGZP6847_REG_PRESSURE      0x06U
#define XGZP6847_REG_TEMPERATURE   0x09U
#define XGZP6847_DEBUG_PERIOD_MS   500U
#define I2C1_SCL_PIN               GPIO_PIN_6
#define I2C1_SDA_PIN               GPIO_PIN_7
#define I2C1_GPIO_PORT             GPIOB
/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;

/* XGZP6847 debug helpers ----------------------------------------------------*/
static uint32_t s_xgzp6847_last_debug_ms = 0U;

static uint8_t xgzp6847_debug_due(void)
{
    uint32_t now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - s_xgzp6847_last_debug_ms) >= XGZP6847_DEBUG_PERIOD_MS) {
        s_xgzp6847_last_debug_ms = now_ms;
        return 1U;
    }

    return 0U;
}

static void xgzp6847_print_i2c_error(const char *op, HAL_StatusTypeDef status)
{
    if (xgzp6847_debug_due() != 0U) {
        printf("XGZP6847 %s fail: status=%d err=0x%08lX state=0x%02X SR1=0x%04lX SR2=0x%04lX SCL=%d SDA=%d\r\n",
               op,
               (int)status,
               (unsigned long)HAL_I2C_GetError(&hi2c1),
               (unsigned int)HAL_I2C_GetState(&hi2c1),
               (unsigned long)hi2c1.Instance->SR1,
               (unsigned long)hi2c1.Instance->SR2,
               (int)HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SCL_PIN),
               (int)HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SDA_PIN));
    }
}

static void i2c1_bus_recover(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint8_t i;
    uint8_t pulse_count = 0U;
    GPIO_PinState scl_before;
    GPIO_PinState sda_before;
    GPIO_PinState scl_after;
    GPIO_PinState sda_after;

    scl_before = HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SCL_PIN);
    sda_before = HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SDA_PIN);

    __HAL_I2C_DISABLE(&hi2c1);
    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin = I2C1_SCL_PIN | I2C1_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(I2C1_GPIO_PORT, &GPIO_InitStruct);

    HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SCL_PIN | I2C1_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(1);

    for (i = 0U; i < 9U; i++) {
        HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(1);
        pulse_count++;

        if (HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SDA_PIN) == GPIO_PIN_SET) {
            break;
        }
    }

    HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SDA_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SCL_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(I2C1_GPIO_PORT, I2C1_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(1);

    scl_after = HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SCL_PIN);
    sda_after = HAL_GPIO_ReadPin(I2C1_GPIO_PORT, I2C1_SDA_PIN);
    printf("I2C1 recover: before SCL=%d SDA=%d, after SCL=%d SDA=%d, pulses=%u\r\n",
           (int)scl_before,
           (int)sda_before,
           (int)scl_after,
           (int)sda_after,
           (unsigned int)pulse_count);

    MX_I2C1_Init();
}

/* I2C1 init function */
void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspInit 0 */

  /* USER CODE END I2C1_MspInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    GPIO_InitStruct.Pin = I2C1_SCL_PIN|I2C1_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* I2C1 clock enable */
    __HAL_RCC_I2C1_CLK_ENABLE();
  /* USER CODE BEGIN I2C1_MspInit 1 */

  /* USER CODE END I2C1_MspInit 1 */
  }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{

  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspDeInit 0 */

  /* USER CODE END I2C1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C1_CLK_DISABLE();

    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);

  /* USER CODE BEGIN I2C1_MspDeInit 1 */

  /* USER CODE END I2C1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
//等待
unsigned char xgzp6847_wait(void)
{
    uint8_t write_data = 0x0A;
    uint8_t read_reg_30 = 0;
    HAL_StatusTypeDef ret;
    
  // 1. 测试发送
    ret = HAL_I2C_Mem_Write(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_CMD, I2C_MEMADD_SIZE_8BIT, &write_data, 1, 100);
    
    // ================= 核心修复逻辑 =================
    if (ret == HAL_BUSY) {  // 如果等于 2
        xgzp6847_print_i2c_error("cmd write busy", ret);
        
        i2c1_bus_recover();
        
        return 1; // 这次先返回失败，跳过本次读取，让 while 循环重新来过
    }
    // ===============================================

    else if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("cmd write", ret);
        return 1; 
    }

    // 2. 正常延时等待转换
    vTaskDelay(pdMS_TO_TICKS(25)); 
    
    // 3. 读取状态
    ret = HAL_I2C_Mem_Read(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_CMD, I2C_MEMADD_SIZE_8BIT, &read_reg_30, 1, 100);
    if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("status read", ret);
        return 1;
    }
    
   // 4. 判断状态
    if ((read_reg_30 & 0x08) == 0) {
        return 0; // 成功
    } else {
        if (xgzp6847_debug_due() != 0U) {
            printf("XGZP6847 busy: reg30=0x%02X\r\n", read_reg_30);
        }
        return 1;
    }
}
//测压差
unsigned char xgzp6847_read_sample(int32_t *pressure_kpa, int16_t *temperature_c)
{
    uint8_t pressure_raw[3] = {0};
    uint8_t temperature_raw[2] = {0};
    uint32_t adc_raw;
    int32_t pressure_adc;
    uint32_t temperature_adc;
    int16_t temperature_value;
    int32_t pressure_value;
    HAL_StatusTypeDef ret;

    if ((pressure_kpa == NULL) || (temperature_c == NULL)) {
        return 1U;
    }

    ret = HAL_I2C_Mem_Read(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_PRESSURE,
                           I2C_MEMADD_SIZE_8BIT, pressure_raw, 3, 100);
    if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("pressure read", ret);
        return 1U;
    }

    ret = HAL_I2C_Mem_Read(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_TEMPERATURE,
                           I2C_MEMADD_SIZE_8BIT, temperature_raw, 2, 100);
    if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("temperature read", ret);
        return 1U;
    }

    adc_raw = ((uint32_t)pressure_raw[0] << 16) |
              ((uint32_t)pressure_raw[1] << 8) |
              (uint32_t)pressure_raw[2];

    if ((adc_raw & 0x800000U) != 0U) {
        pressure_adc = (int32_t)(adc_raw | 0xFF000000U);
    } else {
        pressure_adc = (int32_t)adc_raw;
    }

    pressure_value = (pressure_adc / 4 - OFFSET)   ;

    temperature_adc = ((uint32_t)temperature_raw[0] << 8) | (uint32_t)temperature_raw[1];
    if (temperature_adc > 32768U) {
        temperature_value = (int16_t)(((int32_t)temperature_adc - 65536) / 256);
    } else {
        temperature_value = (int16_t)(temperature_adc / 256U);
    }

    *pressure_kpa = pressure_value;
    *temperature_c = temperature_value;

    if (xgzp6847_debug_due() != 0U) {
        // printf("XGZP6847 rx: p_raw=%02X %02X %02X adc=%ld p=%ldkPa t_raw=%02X %02X t=%dC\r\n",
        //        pressure_raw[0],
        //        pressure_raw[1],
        //        pressure_raw[2],
        //        (long)pressure_adc,
        //        (long)pressure_value,
        //        temperature_raw[0],
        //        temperature_raw[1],
        //        (int)temperature_value);
    }

    return 0U;
}

int xgzp6847_read_pressure(void)
{
    uint8_t pressure_raw[3] = {0};
    HAL_StatusTypeDef ret;
    uint32_t adc_raw;
    int32_t pressure_adc;
    int final_pressure;
     // 1. 读取 3 个字节
    ret = HAL_I2C_Mem_Read(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_PRESSURE, I2C_MEMADD_SIZE_8BIT, pressure_raw, 3, 100);
    if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("pressure read", ret);
        return 0;
    }

    // 2. 拼凑成 24 位原始数据
    adc_raw = ((uint32_t)pressure_raw[0] << 16) | ((uint32_t)pressure_raw[1] << 8) | pressure_raw[2];

    // 3. 处理 24 位有符号数（核心修改）
    if (adc_raw & 0x800000) {
        // 如果最高位(第23位)是1，说明是负数，进行符号位扩展
        pressure_adc = (int32_t)(adc_raw | 0xFF000000); 
    } else {
        // 正数
        pressure_adc = (int32_t)adc_raw;
    }

    // 4. 计算实际压力 (kPa)
    final_pressure = (pressure_adc / 4 - OFFSET)/1000; 

    return final_pressure; 
}

//测温度
short xgzp6847_read_temperature(void)
{
	uint8_t temperature_raw[2] = {0};
    HAL_StatusTypeDef ret;
    uint32_t temperature_adc;
    int32_t temperature_value;
	ret = HAL_I2C_Mem_Read(&hi2c1, XGZP6847_ADDR, XGZP6847_REG_TEMPERATURE, I2C_MEMADD_SIZE_8BIT, temperature_raw,2,100);
    if (ret != HAL_OK) {
        xgzp6847_print_i2c_error("temperature read", ret);
        return 0;
    }

	temperature_adc = ((uint32_t)temperature_raw[0] << 8) | (uint32_t)temperature_raw[1];

	if (temperature_adc > 32768)	//0x8000
	{
		temperature_value = ((int32_t)temperature_adc - 65536) / 256;
	}
	else
	{
		temperature_value = (int32_t)(temperature_adc / 256);
	}
	
	return (short)temperature_value;	

}





/* USER CODE END 1 */
