/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
  
  
  
  //�Ƽ���
  
  
  
  
  
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "rc.h"
#include <stdlib.h>
#include "motor_3508.h"
#include "can.h"
#include "string.h"
#include "usart.h"
#include "W5500_USER.h"  // ����W5500ͷ�ļ�

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR6_CH1_DEADBAND       20        //
#define MOTOR6_CUBE_ANGLE_STEP    50        //

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */


extern uint8_t usart2_rx_buf[16];
extern volatile uint8_t usart2_rx_dma_flag;
extern int16_t target_angle;
extern UART_HandleTypeDef huart1;
volatile int32_t target_angleID6 = 0;
volatile uint32_t target_angleID7 = 0;
volatile uint32_t target_angleID8 = 0;
volatile uint32_t target_angleID9 = 0;
volatile uint32_t target_angleID10 = 0;
volatile uint32_t target_angleID11 = 0;
volatile uint32_t target_angleID12 = 0;

typedef enum {
    MODE_WEAPON = 3,  // ��ȡ����ģʽ
    MODE_LIFT_CONTROL = 1,   // ����ģʽ
	MODE_CUBE =2			//��ȡ����ģʽ
} SystemMode;
SystemMode MODE = MODE_LIFT_CONTROL;//��ʼ��Ϊ����ģʽ

/* USER CODE END Variables */

/* Definitions for MotorControlTask */
osThreadId_t ModeChangeTaskHandle;
const osThreadAttr_t ModeChangeTask_attributes = {
  .name = "ModeChangeTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Definitions for SystemMonitorTask */
osThreadId_t MotorControlTaskHandle;
const osThreadAttr_t MotorControlTask_attributes = {
  .name = "MotorControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Definitions for YourNewTask */
osThreadId_t SystemMonitorTaskHandle;
const osThreadAttr_t SystemMonitorTask_attributes = {
  .name = "SystemMonitorTask",           // ��������
  .stack_size = 1024 * 4,          // ջ��С���������������
  .priority = (osPriority_t) osPriorityNormal,  // ���ȼ�
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void ModeChangeTaskFunction(void *argument);
void MotorControlTaskFunction(void *argument);
void SystemMonitorTaskFunction(void *argument); 
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ModeChangeTask */
  ModeChangeTaskHandle = osThreadNew(ModeChangeTaskFunction, NULL, &ModeChangeTask_attributes);

  /* creation of MotorControlTaskHandle */
  MotorControlTaskHandle = osThreadNew(MotorControlTaskFunction, NULL, &MotorControlTask_attributes);
  
  /* creation of SystemMonitorTaskTask */
  SystemMonitorTaskHandle = osThreadNew(SystemMonitorTaskFunction, NULL, &SystemMonitorTask_attributes);
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}
//174   1811
/* USER CODE BEGIN ModeChangeTaskFunction */
/**
  * @brief  Function implementing the ModeChangeTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_ModeChangeTaskFunction */
void ModeChangeTaskFunction(void *argument) {
    for(;;) {
			//ģʽ�л�
		if(ch[5] == 1)
			{
				MODE = MODE_LIFT_CONTROL;
			}else if(ch[5] == 3){
				MODE = MODE_WEAPON;
			}else if(ch[5] == 2){
				MODE = MODE_CUBE;
			}
       
//        if(ch[4] == 1) {
			if(1) {
//				CAN2_Send_SpeedControlCmd(4000);
////////////////////////////////////////////////////////////////////////////				
//{				
//				// ���Է���CAN��Ϣ��ʾ������׼ID=0x123������=0x01,0x02��
//CAN_TxHeaderTypeDef TxHeader;
//uint8_t TxData[2] = {0x01, 0x02};
//uint32_t TxMailbox;

//TxHeader.StdId = 0x123;        // ��׼ID
//TxHeader.RTR = CAN_RTR_DATA;   // ����֡
//TxHeader.IDE = CAN_ID_STD;     // ��׼IDģʽ
//TxHeader.DLC = 2;              // ���ݳ���2�ֽ�
//TxHeader.TransmitGlobalTime = DISABLE;

//// ������Ϣ
//if (HAL_CAN_AddTxMessage(&hcan2, &TxHeader, TxData, &TxMailbox) == HAL_OK)
//{
//  printf("CAN2���ͳɹ���\n");
//}
//else
//{
//  printf("CAN2����ʧ�ܣ�\n");
//}
//				
//}			
      printf("REMOTE - CH0:%4d, CH1:%4d, CH2:%4d, CH3:%4d, CH4:%4d, CH5:%4d, CH6:%4d, CH7:%4d, CH8:%4d, CH9:%4d | TinyF:%umm,%u%%\r\n",
             ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8], ch[9], tinyf_distance, tinyf_confidence);

 
		// W5500��ع�����ʱ���ã���Ϊδ��������ģ�飩
		 W5500_Socket_Set();											//W5500�˿ڳ�ʼ������

		 W5500_Interrupt_Process();									//W5500�жϴ���������

		 if(W5500_Interrupt)											//����W5500�ж�
		 {
		 	W5500_Interrupt_Process();								//W5500�жϴ���������
		 }

		 if((S0_Data & S_RECEIVE) == S_RECEIVE)			            //���Socket0���յ�����
		 {
		 	S0_Data &= ~S_RECEIVE;
		 	Process_Socket_Data(0);									//W5500���ղ����ͽ��յ�������
		 }
		 else if(		W5500_Send_Delay_Counter >= 500)		            //��ʱ�����ַ���
		 {
			if(S0_State == (S_INIT|S_CONN))
		 	{
		 		S0_Data &= ~S_TRANSMITOK;
		 		memcpy(Tx_Buffer, "\r\n��ã����ŵ��ӣ�����\r\n", 24);
		 		Write_SOCK_Data_Buffer(0, Tx_Buffer, 24);			//ָ��Socket(0~7)�������ݴ���,�˿�0����23�ֽ�����
		 	}
		 	W5500_Send_Delay_Counter=0;
	 }
        }
			osDelay(10); 
    }
}
/* USER CODE BEGIN MotorControlTaskFunction */
/**
  * @brief  Function implementing the MotorControlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_MotorControlTaskFunction */
void MotorControlTaskFunction(void *argument) {
	
    // ��ʼ����ʱ��ر���
    TickType_t xLastWakeTime;
    TickType_t xFrequency = pdMS_TO_TICKS(10);  // 10ms����


    // �Ƕȱ仯����ÿ10ms�仯20�ȣ�

    // ��ȡ��ǰʱ����Ϊ��ʼʱ��
    xLastWakeTime = xTaskGetTickCount();
    uint8_t cube_lift_ref_inited = 0;
    
    for(;;) {
		if(MODE == MODE_LIFT_CONTROL)  // ��������ģʽ
		{
      cube_lift_ref_inited = 0;
  		//ǰ���������׵�����
		if(ch[4] == 1){
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
		}else if(ch[4] == 3){
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
		}
     

	}else if(MODE == MODE_CUBE)		// �������ģʽ
		{
      if(cube_lift_ref_inited == 0){
        target_angleID6 = (int32_t)(motor3508_group.motors[5].total_ecd * 360.0f / ENCODER_MAX);
        cube_lift_ref_inited = 1;
      }

      int16_t ch1_val = ch[1];
      if(ch1_val > MOTOR6_CH1_DEADBAND){
        target_angleID6 += MOTOR6_CUBE_ANGLE_STEP;
      } else if(ch1_val < -MOTOR6_CH1_DEADBAND){
        target_angleID6 -= MOTOR6_CUBE_ANGLE_STEP;
      }
        
        // ����������ͬ���������
//        if(ch[7] == 1) {
//            target_angleID9 += ANGLE_INCREMENT_PER_CYCLE;
//			target_angleID10 -= ANGLE_INCREMENT_PER_CYCLE;//�������Ƽ�צ�ĵ�������෴��
//        } else if(ch[7] == 3) {
//            target_angleID9 -= ANGLE_INCREMENT_PER_CYCLE;
//			target_angleID10 += ANGLE_INCREMENT_PER_CYCLE;//�������Ƽ�צ�ĵ�������෴��
//        }
//        
//        if(ch[6] == 1) {
//            target_angleID11 -= ANGLE_INCREMENT_PER_CYCLE;
//			target_angleID12 += ANGLE_INCREMENT_PER_CYCLE;//�������Ƽ�צ�ĵ�������෴��
//        } else if(ch[6] == 3) {
//            target_angleID11 += ANGLE_INCREMENT_PER_CYCLE;
//			target_angleID12 -= ANGLE_INCREMENT_PER_CYCLE;//�������Ƽ�צ�ĵ�������෴��
//		}
		
		//�н����׵�����
//		if(ch[8] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);//PF0
//		}else if(ch[9] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
//		}
		
		
//		//ǰ���������׵�����
//		if(ch[4] == 1){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
//		}else if(ch[4] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
//		}
	}else{
      cube_lift_ref_inited = 0;
    }
//        ProcessReceivedData();
//        printf("angle:%d,%d\r\n", target_angleID7, target_angleID8);
	// ʹ��vTaskDelayUntilȷ����ȷ������ִ��
	vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
  /* USER CODE END MotorControlTaskFunction */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

void SystemMonitorTaskFunction(void *argument)
{
	/////////////////////////
//	 printf("=== ϵͳ���� CAN ״̬ ===\n");
//    Simple_CAN_Check();
	///////////////////////////
  /* USER CODE BEGIN SystemMonitorTaskFunction */
  // 1. ������������������ʵ�ʻ�е�ṹ��д����λ��m��
  #define WHEEL_RADIUS   0.076f   // ���Ӱ뾶
    #define WHEEL_ROT_RADIUS        0.347f        //��ת�뾶

  // 2. ���Ʋ����������ã���λ��ת��ϵ����
  #define MAX_LINEAR_SPEED  3.0f   // ������ٶȣ�m/s����ǰ��/ƽ�ƣ�
  #define MAX_ANGULAR_SPEED 2.0f   // �����ת���ٶȣ�rad/s��
  #define RC_MID            992   // ң����ͨ���е�ֵ

  // 3. �������������1:��ת��-1:��ת�����ݽ��ߵ�����
  const int8_t MOTOR_DIR[4] = {1, 1, -1, -1};  // [��ǰ, �� ǰ, ���, �Һ�]

  // 4. ң����ͨ��ӳ�䣨����ʵ��ң�������壩
  #define CH_VX 2   // ǰ���ٶ�ͨ����ch[2]��
  #define CH_VY 0   // ����ƽ��ͨ����ch[0]��
  #define CH_VW 3  // ��ת���ٶ�ͨ����ch[3]��

  // ��ʱ����
  float vx, vy, vw;                  // ���������ɶ��ٶȣ�m/s, m/s, rad/s��
  float wheel_speed[4];              // �ĸ����ӵ�Ŀ�����ٶȣ�m/s��
  int16_t motor_target_speed[4];     // �ĸ������Ŀ��ת�٣�dps��
  uint32_t monitor_count = 0;
  uint32_t last_time = HAL_GetTick();
  uint32_t current_time;
  uint32_t period_ms;
  
  for(;;)
  {
    {
		 monitor_count++;
        current_time = HAL_GetTick();
        period_ms = current_time - last_time;
        last_time = current_time;
        
        // ���ʵ�ʿ�������
        if(period_ms > 1500) { // ������ڳ���15ms�ͱ���
            printf("!!! ���������쳣: %ums !!!\r\n", period_ms);
        }
      // --------------------------
      // ����1����ȡң����ͨ����ӳ��Ϊvx��vy��vw
      // --------------------------
      // ͨ��ֵ��Χת��Ϊ[-1,1]��һ��ֵ
      float rc_vx = (ch[CH_VX] - 0) / 600.0f;  // ǰ�������-1~1��
      float rc_vy = (ch[CH_VY] - 0) / 600.0f;  // ����ƽ�Ʊ�����-1~1��
      float rc_vw = (ch[CH_VW] - 0) / 600.0f;  // ��ת������-1~1��

      // ӳ��Ϊʵ���ٶȣ���������ٶ����ƣ�
      vx = rc_vx * MAX_LINEAR_SPEED;    // ǰ���ٶȣ�����ǰ��������
      vy = rc_vy * MAX_LINEAR_SPEED;    // ����ƽ���ٶȣ������ң�������
      vw = rc_vw * MAX_ANGULAR_SPEED;   // ��ת���ٶȣ�����˳ʱ�룬������ʱ�룩


      // --------------------------
      // ����2�������ĸ����ӵ�Ŀ�����ٶȣ�m/s��
      // �����ķ���ٶȷ��乫ʽ�����ģ���
      // --------------------------
     
      wheel_speed[0] = vx + vy + vw; //* WHEEL_ROT_RADIUS;  // ��ǰ
      wheel_speed[1] = vx - vy + vw ;//* WHEEL_ROT_RADIUS;  // ��ǰ
      wheel_speed[2] = vx - vy - vw ;//* WHEEL_ROT_RADIUS;  // ���
      wheel_speed[3] = vx + vy - vw ;//* WHEEL_ROT_RADIUS;  // �Һ�

  
      // --------------------------
      // ����3�����������ٶ�ת��Ϊ���ת�٣�dps��
      // ��ʽ��ת��(dps) = (���ٶ�(m/s) / �����ܳ�(m)) * 360(dps)
      // �����ܳ� = 2 * �� * ���Ӱ뾶
      // --------------------------
      const float WHEEL_CIRCUMFERENCE = 2 * 3.14159f * WHEEL_RADIUS;  // �����ܳ�(m)
      for(int i=0; i<4; i++)
      {
        // ���ٶȡ�ת�٣�dps����(m/s) / (m/Ȧ) = Ȧ/s �� ��360 = ��/s
        motor_target_speed[i] = (int16_t)(wheel_speed[i] / WHEEL_CIRCUMFERENCE * 360.0f);
        
        // �������������ݵ����װ����
        motor_target_speed[i] *= MOTOR_DIR[i];
        
        // �������ת�٣����������
        if(motor_target_speed[i] > 5000) motor_target_speed[i] = 5000;
        else if(motor_target_speed[i] < -5000) motor_target_speed[i] = -5000;
      }

     //can1 ID1-5  can2  ID7-8
      // --------------------------
      // ID 1-4
      // --------------------------
      motor3508_group.motors[0].target_speed = motor_target_speed[0];//motor_target_speed[0];  // ??ID1
      motor3508_group.motors[1].target_speed = motor_target_speed[1];  // ??ID2
      motor3508_group.motors[2].target_speed = motor_target_speed[2];  // ??ID3
      motor3508_group.motors[3].target_speed = motor_target_speed[3];  // ??ID4

      // ch[1] -> ID5С�֣��ٶȻ�������ģʽ��ʹ�ã�
      int16_t ch1_val = ch[1];
      int16_t m5_target = (int16_t)(ch1_val * (5000.0f / 600.0f));
      if (m5_target > 5000) m5_target = 5000;
      else if (m5_target < -5000) m5_target = -5000;
      if (MODE == MODE_CUBE) {
        motor3508_group.motors[4].target_speed = 0;
      } else {
        motor3508_group.motors[4].target_speed = m5_target;  // ID5С���ٶȻ�
      }

      // ??ID7?8 ?????????? 0?
	  motor3508_group.motors[5].target_angle = target_angleID6;
      motor3508_group.motors[6].target_angle = target_angleID7;  // ??ID7 (CAN2 ID=1)
      motor3508_group.motors[7].target_angle = target_angleID8;  // ??ID8 (CAN2 ID=2)
	  motor3508_group.motors[8].target_angle = target_angleID9;
	  motor3508_group.motors[9].target_angle = target_angleID10;
	  motor3508_group.motors[10].target_angle = target_angleID11;
	  motor3508_group.motors[11].target_angle = target_angleID12;
//	  if(ch[5]==1){
//		  motor3508_group.motors[6].target_angle -=10000;
//	  }else if(ch[5]==3)motor3508_group.motors[6].target_angle +=10000;
//       if(ch[6]==1){
//		  motor3508_group.motors[7].target_angle +=10000;
//	  }else if(ch[6]==3)motor3508_group.motors[7].target_angle -=10000;

      // 5-12
      for (int i = 5; i < MOTOR_LOGIC_COUNT; i++) motor3508_group.motors[i].target_speed = 0;

      Motor3508_AngleControl();
      Motor3508_SpeedControl();



      // ������Ϣ�����ڴ�ӡ��
      // --------------------------
//      printf("vx:%.2f, vy:%.2f, vw:%.2f | ", vx, vy, vw);
////      printf("LF:%d, RF:%d, LR:%d, RR:%d\r\n",
////             motor_target_speed[0], motor_target_speed[1],
////             motor_target_speed[2], motor_target_speed[3]);
//	  printf("LF:%d, RF:%d, LR:%d, RR:%d\r\n",
//             motor3508_group.motor1.target_speed, motor3508_group.motor2.target_speed,
//             motor3508_group.motor3.target_speed, motor3508_group.motor4.target_speed);
//	  
//		printf("%d %d %d %d\r\n",ch[0],ch[1],ch[2],ch[3]);
//		printf("Motor1 - Target:%d, Actual:%d, Output:%d, Current:%d\r\n",
//             motor3508_group.motor1.target_speed,
//             motor3508_group.motor1.speed,
//             motor3508_group.motor1.output,
//             motor3508_group.motor1.current);
//             
//		printf("CAN Status - MailboxesFree:%d\n", HAL_CAN_GetTxMailboxesFreeLevel(&hcan1));
    }

    osDelay(10);  // 10ms���ڸ��£�������������ͬ����
  }
  /* USER CODE END SystemMonitorTaskFunction */
}


