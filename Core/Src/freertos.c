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
  
  
  
  //黄佳阳
  
  
  
  
  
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
#include "W5500_USER.h"  // 添加W5500头文件

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR6_CH1_DEADBAND       20        // 方块模式CH1死区
#define MOTOR6_CUBE_ANGLE_STEP    62        // 每周期角度增量
#define MOTOR7_WEAPON_CH1_DEADBAND 20       // 武器模式CH1死区
#define MOTOR7_WEAPON_ANGLE_STEP   50       // ID7武器模式每周期角度增量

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
volatile int32_t target_angleID7 = 0;
volatile uint32_t target_angleID8 = 0;
volatile uint32_t target_angleID9 = 0;
volatile uint32_t target_angleID10 = 0;
volatile uint32_t target_angleID11 = 0;
volatile uint32_t target_angleID12 = 0;

typedef enum {
    MODE_WEAPON = 3,  // 夹取武器模式
    MODE_LIFT_CONTROL = 1,   // 升降模式
	MODE_CUBE =2			//夹取方块模式
} SystemMode;
SystemMode MODE = MODE_LIFT_CONTROL;//初始化为升降模式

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
  .name = "SystemMonitorTask",           // 任务名称
  .stack_size = 1024 * 4,          // 栈大小（根据需求调整）
  .priority = (osPriority_t) osPriorityNormal,  // 优先级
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
			//模式切换
		if(RC_Receive_ch(5) == 1)
			{
				MODE = MODE_LIFT_CONTROL;
			}else if(RC_Receive_ch(5) == 3){
				MODE = MODE_WEAPON;
			}else if(RC_Receive_ch(5) == 2){
				MODE = MODE_CUBE;
			}
       
//        if(ch[4] == 1) {
			if(1) {
//				CAN2_Send_SpeedControlCmd(4000);
////////////////////////////////////////////////////////////////////////////				
//{				
//				// 测试发送CAN消息（示例：标准ID=0x123，数据=0x01,0x02）
//CAN_TxHeaderTypeDef TxHeader;
//uint8_t TxData[2] = {0x01, 0x02};
//uint32_t TxMailbox;

//TxHeader.StdId = 0x123;        // 标准ID
//TxHeader.RTR = CAN_RTR_DATA;   // 数据帧
//TxHeader.IDE = CAN_ID_STD;     // 标准ID模式
//TxHeader.DLC = 2;              // 数据长度2字节
//TxHeader.TransmitGlobalTime = DISABLE;

//// 发送消息
//if (HAL_CAN_AddTxMessage(&hcan2, &TxHeader, TxData, &TxMailbox) == HAL_OK)
//{
//  printf("CAN2发送成功！\n");
//}
//else
//{
//  printf("CAN2发送失败！\n");
//}
//				
//}			
      printf("REMOTE - CH0:%4d, CH1:%4d, CH2:%4d, CH3:%4d, CH4:%4d, CH5:%4d, CH6:%4d, CH7:%4d, CH8:%4d, CH9:%4d | TinyF:%umm,%u%%\r\n",
             RC_Receive_ch(0), RC_Receive_ch(1), RC_Receive_ch(2), RC_Receive_ch(3), RC_Receive_ch(4), RC_Receive_ch(5), RC_Receive_ch(6), RC_Receive_ch(7), RC_Receive_ch(8), RC_Receive_ch(9), tinyf_distance, tinyf_confidence);

 
		// W5500相关功能临时保留
		 W5500_Socket_Set();											//W5500端口初始化配置

		 W5500_Interrupt_Process();									//W5500中断处理程序框架

		 if(W5500_Interrupt)											//处理W5500中断
		 {
            W5500_Interrupt_Process();                                //W5500中断处理程序框架
		 }

		 if((S0_Data & S_RECEIVE) == S_RECEIVE)			            //如果Socket0接收到数据
		 {
		 	S0_Data &= ~S_RECEIVE;
            Process_Socket_Data(0);                                    //W5500接收并发送接收到的数据
		 }
		 else if(		W5500_Send_Delay_Counter >= 500)		            //定时发送字符串
		 {
			if(S0_State == (S_INIT|S_CONN))
		 	{
		 		S0_Data &= ~S_TRANSMITOK;
                memcpy(Tx_Buffer, "\r\n你好,优信电子!!!\r\n", 24);
                Write_SOCK_Data_Buffer(0, Tx_Buffer, 24);            //指定Socket(0~7)发送数据处理,端口0发送23字节数据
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
	
    // 初始化定时相关变量
    TickType_t xLastWakeTime;
    TickType_t xFrequency = pdMS_TO_TICKS(10);  // 10ms周期


    // 角度控制由遥控输入调整

    // 获取当前时间作为起始时间
    xLastWakeTime = xTaskGetTickCount();
    uint8_t cube_lift_ref_inited = 0;
    uint8_t weapon_ref_inited = 0;
    
    for(;;) {
		if(MODE == MODE_LIFT_CONTROL)  // 升降控制模式
		{
      cube_lift_ref_inited = 0;
      weapon_ref_inited = 0;
        //上下伸缩气缸的配置
		if(RC_Receive_ch(4) == 1){
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
		}else if(RC_Receive_ch(4) == 3){
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
		}
     

	}else if(MODE == MODE_CUBE)		// 方块控制模式
		{
      weapon_ref_inited = 0;
      if(cube_lift_ref_inited == 0){
        target_angleID6 = (int32_t)(motor3508_group.motors[5].total_ecd * 360.0f / ENCODER_MAX);
        cube_lift_ref_inited = 1;
      }

      int16_t ch1_val = RC_Receive_ch(1);
      if(ch1_val > MOTOR6_CH1_DEADBAND){
        target_angleID6 += MOTOR6_CUBE_ANGLE_STEP;
      } else if(ch1_val < -MOTOR6_CH1_DEADBAND){
        target_angleID6 -= MOTOR6_CUBE_ANGLE_STEP;
      }
        
        // 两组两个的同步电机配置
//        if(ch[7] == 1) {
//            target_angleID9 += ANGLE_INCREMENT_PER_CYCLE;
//				target_angleID10 -= ANGLE_INCREMENT_PER_CYCLE;//两个控制夹爪的电机镜像相反。
//        } else if(ch[7] == 3) {
//            target_angleID9 -= ANGLE_INCREMENT_PER_CYCLE;
//				target_angleID10 += ANGLE_INCREMENT_PER_CYCLE;//两个控制夹爪的电机镜像相反。
//        }
//        
//        if(ch[6] == 1) {
//            target_angleID11 -= ANGLE_INCREMENT_PER_CYCLE;
//				target_angleID12 += ANGLE_INCREMENT_PER_CYCLE;//两个控制夹爪的电机镜像相反。
//        } else if(ch[6] == 3) {
//            target_angleID11 += ANGLE_INCREMENT_PER_CYCLE;
//				target_angleID12 -= ANGLE_INCREMENT_PER_CYCLE;//两个控制夹爪的电机镜像相反。
//		}
		
		//夹紧气缸的配置
//		if(ch[8] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);//PF0
//		}else if(ch[9] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
//		}
		
		
//		//前后伸缩气缸的配置
//		if(ch[4] == 1){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
//		}else if(ch[4] == 3){
//			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
//		}
	}else if(MODE == MODE_WEAPON) { // 夹取武器模式：ID7多圈位置环
      cube_lift_ref_inited = 0;
      if(weapon_ref_inited == 0){
        // 进入武器模式时锁定当前角度，避免目标角突变
        target_angleID7 = (int32_t)(motor3508_group.motors[6].total_ecd * 360.0f / ENCODER_MAX);
        weapon_ref_inited = 1;
      }

      int16_t ch1_val = RC_Receive_ch(1);
      if(ch1_val > MOTOR7_WEAPON_CH1_DEADBAND){
        target_angleID7 += MOTOR7_WEAPON_ANGLE_STEP;
      } else if(ch1_val < -MOTOR7_WEAPON_CH1_DEADBAND){
        target_angleID7 -= MOTOR7_WEAPON_ANGLE_STEP;
      }
	}else{
      cube_lift_ref_inited = 0;
      weapon_ref_inited = 0;
    }
//        ProcessReceivedData();
//        printf("angle:%d,%d\r\n", target_angleID7, target_angleID8);
	// 使用vTaskDelayUntil确保精确的周期执行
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
//	 printf("=== 系统启动 CAN 状态 ===\n");
//    Simple_CAN_Check();
	///////////////////////////
  /* USER CODE BEGIN SystemMonitorTaskFunction */
  // 1. 底盘物理参数（根据实际机械结构填写，单位：m）
  #define WHEEL_RADIUS   0.076f   // 轮子半径
  #define WHEEL_ROT_RADIUS        0.347f        //旋转半径

  // 2. 控制参数（调试用，单位：转换系数）
  #define MAX_LINEAR_SPEED  3.0f   // 最大线速度（m/s，如前进/平移）
  #define MAX_ANGULAR_SPEED 2.0f   // 最大旋转角速度（rad/s）
  #define RC_MID            992   // 遥控器通道中点值

  // 3. 电机方向修正（1:正转，-1:反转，根据接线调整）
  const int8_t MOTOR_DIR[4] = {1, 1, -1, -1};  // [左前, 右 前, 左后, 右后]

  // 4. 遥控器通道映射（根据实际遥控器定义）
  #define CH_VX 2   // 前后速度通道（ch[2]）
  #define CH_VY 0   // 左右平移通道（ch[0]）
  #define CH_VW 3  // 旋转角速度通道（ch[3]）

  // 临时变量
  float vx, vy, vw;                  // 底盘三自由度速度（m/s, m/s, rad/s）
  float wheel_speed[4];              // 四个轮子的目标线速度（m/s）
  int16_t motor_target_speed[4];     // 四个电机的目标转速（dps）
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
        
        // 检查实际控制周期
        if(period_ms > 1500) { // 如果周期超过15ms就报警
            printf("!!! 控制周期异常: %ums !!!\r\n", period_ms);
        }
      // --------------------------
      // 步骤1：读取遥控器通道并映射为vx、vy、vw
      // --------------------------
      // 通道值范围转换为[-1,1]归一化值
      float rc_vx = (RC_Receive_ch(CH_VX) - 0) / 600.0f;  // 前后比例（-1~1）
      float rc_vy = (RC_Receive_ch(CH_VY) - 0) / 600.0f;  // 左右平移比例（-1~1）
      float rc_vw = (RC_Receive_ch(CH_VW) - 0) / 600.0f;  // 旋转比例（-1~1）

      // 映射为实际速度（乘以最大速度限制）
      vx = rc_vx * MAX_LINEAR_SPEED;    // 前后速度（正：前，负：后）
      vy = rc_vy * MAX_LINEAR_SPEED;    // 左右平移速度（正：右，负：左）
      vw = rc_vw * MAX_ANGULAR_SPEED;   // 旋转角速度（正：顺时针，负：逆时针）


      // --------------------------
      // 步骤2：计算四个轮子的目标线速度（m/s）
      // 麦克纳姆轮速度分配公式（核心！）
      // --------------------------
     
      wheel_speed[0] = vx + vy + vw; //* WHEEL_ROT_RADIUS;  // 左前
      wheel_speed[1] = vx - vy + vw ;//* WHEEL_ROT_RADIUS;  // 右前
      wheel_speed[2] = vx - vy - vw ;//* WHEEL_ROT_RADIUS;  // 左后
      wheel_speed[3] = vx + vy - vw ;//* WHEEL_ROT_RADIUS;  // 右后

  
      // --------------------------
      // 步骤3：将轮子线速度转换为电机转速（dps）
      // 公式：转速(dps) = (线速度(m/s) / 轮子周长(m)) * 360(dps)
      // 轮子周长 = 2 * π * 轮子半径
      // --------------------------
      const float WHEEL_CIRCUMFERENCE = 2 * 3.14159f * WHEEL_RADIUS;  // 轮子周长(m)
      for(int i=0; i<4; i++)
      {
        // 线速度→转速（dps）：(m/s) / (m/圈) = 圈/s → ×360 = 度/s
        motor_target_speed[i] = (int16_t)(wheel_speed[i] / WHEEL_CIRCUMFERENCE * 360.0f);
        
        // 方向修正（根据电机安装方向）
        motor_target_speed[i] *= MOTOR_DIR[i];
        
        // 限制最大转速（保护电机）
        if(motor_target_speed[i] > 5000) motor_target_speed[i] = 5000;
        else if(motor_target_speed[i] < -5000) motor_target_speed[i] = -5000;
      }

     //can1 ID1-5  can2  ID7-8
      // --------------------------
      // ID 1-4
      // --------------------------
      motor3508_group.motors[0].target_speed = motor_target_speed[0];//motor_target_speed[0];  // ID1
      motor3508_group.motors[1].target_speed = motor_target_speed[1];  // ID2
      motor3508_group.motors[2].target_speed = motor_target_speed[2];  // ID3
      motor3508_group.motors[3].target_speed = motor_target_speed[3];  // ID4
      // ch[1]仅在升降模式控制ID5，其他模式下ID5停转
      if (MODE == MODE_LIFT_CONTROL) {
        int16_t ch1_val = RC_Receive_ch(1);
        int16_t m5_target = (int16_t)(ch1_val * (5000.0f / 600.0f));
        if (m5_target > 5000) m5_target = 5000;
        else if (m5_target < -5000) m5_target = -5000;
        motor3508_group.motors[4].target_speed = m5_target;  // ID5
      } else {
        motor3508_group.motors[4].target_speed = 0;
      }
      // ID6-ID12角度控制
	  motor3508_group.motors[5].target_angle = target_angleID6;
      motor3508_group.motors[6].target_angle = target_angleID7;  // ID7 (CAN2 ID=1)
      motor3508_group.motors[7].target_angle = target_angleID8;  // ID8 (CAN2 ID=2)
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



      // 调试信息（串口打印）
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

    osDelay(10);  // 10ms周期更新（与电机控制周期同步）
  }
  /* USER CODE END SystemMonitorTaskFunction */
}
