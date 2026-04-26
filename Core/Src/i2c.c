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
/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;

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
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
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
//�ȴ�
//unsigned char xgzp6847_wait(void)
//{
//    uint8_t write_data = 0x0A;
//    uint8_t read_reg_30 = 0;
//    
//    // ���Ͳ���ָ��
//    if (HAL_I2C_Mem_Write(&hi2c1, (0x6D << 1), 0x30, I2C_MEMADD_SIZE_8BIT, &write_data, 1, 100) != HAL_OK)
//        return 1;

//    // ѭ����ѯ״̬
//    for(int i = 0; i < 10; i++) // ���� 50ms
//    {
//        // �ؼ������� osDelay���ó� CPU �������������
//        osDelay(5); 
//        
//        if (HAL_I2C_Mem_Read(&hi2c1, (0x6D << 1), 0x30, I2C_MEMADD_SIZE_8BIT, &read_reg_30, 1, 100) == HAL_OK)
//        {
//            if ((read_reg_30 & 0x08) == 0) return 0; // ת�����
//        }
//    }
//    return 1; // ��ʱ
//}
unsigned char xgzp6847_wait(void)
{
    uint8_t write_data = 0x0A;
    uint8_t read_reg_30 = 0;
    HAL_StatusTypeDef ret;
    
    // 1. ���Է���
    ret = HAL_I2C_Mem_Write(&hi2c1, (0x6D << 1), 0x30, I2C_MEMADD_SIZE_8BIT, &write_data, 1, 100);
    
    // ================= �����޸��߼� =================
    if (ret == HAL_BUSY) { // ������� 2
        // printf("I2C is BUSY! Forcing hardware reset...\r\n");
        
        // ǿ�Ƹ�λ I2C1 Ӳ�����൱�ڰε���Ƭ���ڲ� I2C ����ĵ�Դ��
        __HAL_RCC_I2C1_FORCE_RESET();
        vTaskDelay(pdMS_TO_TICKS(2)); // �����ϵ��͸
        
        // �ͷŸ�λ������ͨ�磩
        __HAL_RCC_I2C1_RELEASE_RESET();
        
        // ���³�ʼ�� I2C (�������������Ǹ�ûɾ�ĳ�ʼ������)
        MX_I2C1_Init();
        
        return 1; // ����ȷ���ʧ�ܣ��������ζ�ȡ���� while ѭ����������
    }
    // ===============================================

    else if (ret != HAL_OK) {
        // printf("I2C Write Error: %d\r\n", ret); 
        return 1; 
    }

    // 2. ������ʱ�ȴ�ת��
    vTaskDelay(pdMS_TO_TICKS(25)); 
    
    // 3. ��ȡ״̬
    ret = HAL_I2C_Mem_Read(&hi2c1, (0x6D << 1), 0x30, I2C_MEMADD_SIZE_8BIT, &read_reg_30, 1, 100);
    if (ret != HAL_OK) {
        // printf("I2C Read Error: %d\r\n", ret);
        return 1;
    }
    
    // 4. �ж�״̬
    if ((read_reg_30 & 0x08) == 0) {
        return 0; // �ɹ�
    } else {
        // printf("Sensor is still busy (0x30 = %02X)\r\n", read_reg_30);
        return 1;
    }
}
//��ѹ��
int xgzp6847_read_pressure(void)
{
    uint8_t pressure_raw[3];
    // 1. ��ȡ 3 ���ֽ�
    HAL_I2C_Mem_Read(&hi2c1, (0x6D << 1), 0x06, I2C_MEMADD_SIZE_8BIT, pressure_raw, 3, 100);

    // 2. ƴ�ճ� 24 λԭʼ����
    uint32_t adc_raw = (pressure_raw[0] << 16) | (pressure_raw[1] << 8) | pressure_raw[2];

    // 3. ���� 24 λ�з������������޸ģ�
    int32_t pressure_adc;
    if (adc_raw & 0x800000) {
        // ������λ(��23λ)��1��˵���Ǹ��������з���λ��չ
        pressure_adc = (int32_t)(adc_raw | 0xFF000000); 
    } else {
        // ����
        pressure_adc = (int32_t)adc_raw;
    }

    // 4. ����ʵ��ѹ�� (kPa)
    int final_pressure = (pressure_adc / 4 - OFFSET)/1000; 

    return final_pressure; 
}

//���¶�
short xgzp6847_read_temperature(void)
{
	uint8_t temperature_raw[2];
	HAL_I2C_Mem_Read(&hi2c1, (0x6D << 1), 0x09, I2C_MEMADD_SIZE_8BIT, temperature_raw,2,100);

	uint32_t temperature_adc = (temperature_raw[0] << 8) | (temperature_raw[1] << 0) ;

	if (temperature_adc > 32786)	//0x8000
	{
		temperature_adc = (temperature_adc - 65536) / 256;
	}
	else
	{
		temperature_adc = temperature_adc / 256;
	}
	
	return temperature_adc;	/* �C */

}





/* USER CODE END 1 */
