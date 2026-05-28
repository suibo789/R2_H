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
  
  
 // -691472    -674021
  
  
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
#include "auto_control.h"
#include "W5500_USER.h"  // 添加W5500头文件
#include "i2C.h"
#include "IMU_PID.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR6_CUBE_ANGLE_STEP    6         // 每周期角度增量
#define MOTOR7_WEAPON_ANGLE_STEP   50       // ID7武器模式每周期角度增量

#define MYACTUATOR_WEAPON_ANGLE_STEP   40      // 方块角度夹取模式每10ms周期角度增量(巧合也是每秒转动的角度)
#define MYACTUATOR_WEAPON_MAX_SPEED    60 // A4指令最大速度(dps)

#define DAMIAO_MOTOR_CAN_ID            0x01U
#define DAMIAO_ZERO_MAX_SPEED          5.0f        // rad/s
#define DMID6_MYACT_INIT_DELAY_MS      800U        // 上电后等待通信稳定，再做三电机零点保持初始化

#define CONTROL_TASK_PERIOD_MS     10U
#define COMM_TASK_PERIOD_MS        10U
#define MONITOR_TASK_PERIOD_MS     20U
#define NET_CTRL_TIMEOUT_MS        500U
#define IR_SENSOR_OFFLINE_TIMEOUT_MS 500U

/* DM-IMU CAN 配置（按实物ID/接线修改） */
#define DMIMU_CAN_ID               0x01U
#define DMIMU_MST_ID               0x11U
#define DMIMU_CAN_HANDLE           (&hcan2)

//夹取武器电机的位置环控制角度
// 填入手动测出来的两个目标位置的 total_ecd 值
#define ID7_TARGET_ECD_Y     6000     // 对接时的 total_ecd
#define ID7_TARGET_ECD_X     0          // 初始时的 total_ecd


/*
 * 宏逐条说明：
 * MOTOR6_CUBE_ANGLE_STEP：
 *   方块模式下，ID6 每个控制周期的目标角增量（用于角度环累加）。
 * MOTOR7_WEAPON_ANGLE_STEP：
 *   武器模式下，ID7 每个控制周期的目标角增量。
 * MYACTUATOR_WEAPON_ANGLE_STEP：
 *   脉塔电机 A4 位置模式下，每周期目标角增量（单位：0.01度）。
 * MYACTUATOR_WEAPON_MAX_SPEED：
 *   脉塔 A4 绝对位置指令的最大速度限制（单位：dps）。
 * DAMIAO_MOTOR_CAN_ID：
 *   达妙电机的 CAN 标准帧 ID。
 * DAMIAO_ZERO_TARGET_ANGLE：
 *   达妙基准目标角，自动姿态以此为零点设置参考。
 * DAMIAO_ZERO_MAX_SPEED：
 *   达妙回零时使用的最大速度限制（单位：dps）。
 * CONTROL_TASK_PERIOD_MS：
 *   电机控制主任务周期（单位：ms）。
 * COMM_TASK_PERIOD_MS：
 *   通信任务周期（单位：ms）。
 * MONITOR_TASK_PERIOD_MS：
 *   系统监控/打印任务周期（单位：ms）。
 * NET_CTRL_TIMEOUT_MS：
 *   上位机网络控制超时保护阈值（单位：ms）。
 * DMIMU_CAN_ID：
 *   发送给 IMU 的命令目标 ID。
 * DMIMU_MST_ID：
 *   IMU 返回给主控的回包 ID。
 * DMIMU_CAN_HANDLE：
 *   IMU 使用的 CAN 口句柄（当前绑定 hcan2）。
 * ID7_TARGET_ECD_Y：
 *   武器模式下 ID7 的对接位（标定值）。
 * ID7_TARGET_ECD_X：
 *   武器模式下 ID7 的初始位（标定值）。
 */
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
volatile uint8_t g_myactuator_zeroing_in_progress = 0U;     // 脉塔零点写入进行中标志，1 表示正在执行 Stop/写零点/复位流程
volatile uint8_t g_myactuator_zero_target_reset_request = 0U; // 脉塔零点写入完成后的目标角复位请求，1 表示控制任务需将目标角清零
/* 上位机下发的目标航向角（单位：0.01°，即 cdeg）。由 W5500 解析线程更新。 */
volatile int16_t g_host_target_yaw_cdeg = 0;
/* 存储气压和温度的全局变量（方便其他任务调用） */
volatile int32_t g_current_pressure = 0;
volatile int16_t g_current_temperature = 0;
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
  .name = "CommTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for SystemMonitorTask */
osThreadId_t MotorControlTaskHandle;
const osThreadAttr_t MotorControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Definitions for YourNewTask */
osThreadId_t SystemMonitorTaskHandle;
const osThreadAttr_t SystemMonitorTask_attributes = {
  .name = "MonitorTask",           // 任务名称
  .stack_size = 1024 * 4,          // 栈大小（根据需求调整）
  .priority = (osPriority_t) osPriorityLow,  // 优先级
};

/* 气压计任务句柄与属性 */
osThreadId_t PressureSensorTaskHandle;
const osThreadAttr_t PressureSensorTask_attributes = {
  .name = "PressureTask",
  .stack_size = 512 * 4,           // 气压计逻辑较简单，2KB足够
  .priority = (osPriority_t) osPriorityBelowNormal, // 优先级建议低于电机控制
};

/* 脉塔+达妙零点设置任务句柄与属性 */
osThreadId_t MyActDamiaoZeroTaskHandle;
const osThreadAttr_t MyActDamiaoZeroTask_attributes = {
  .name = "MyActDamiaoZeroTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

osThreadId_t DMid6MyActInitTaskHandle;
const osThreadAttr_t DMid6MyActInitTask_attributes = {
  .name = "DMid6MyActInit",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* USER CODE END FunctionPrototypes */

void ModeChangeTaskFunction(void *argument);
void MotorControlTaskFunction(void *argument);
void SystemMonitorTaskFunction(void *argument); 
void PressureSensorTaskFunction(void *argument); 
void MyActDamiaoZeroTaskFunction(void *argument);
void DMid6MyActInitTaskFunction(void *argument);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS 初始化函数
  * @param  None
  * @retval None
  */
/*
 * FreeRTOS 初始化说明：
 * 1) ModeChangeTask      通信/W5500相关处理
 * 2) MotorControlTask    运动与执行机构控制主循环
 * 3) SystemMonitorTask   调试监控串口输出
 * 4) pressureSensorTask  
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
  
  PressureSensorTaskHandle = osThreadNew(PressureSensorTaskFunction, NULL, &PressureSensorTask_attributes);

  /* Create one-shot init task: delay then trigger ID6/MYACT/DAMIAO zero-hold via AutoControl. */
  DMid6MyActInitTaskHandle = osThreadNew(DMid6MyActInitTaskFunction, NULL, &DMid6MyActInitTask_attributes);

  /* Disable zeroing task: do not create MyActDamiaoZeroTask thread. */
  MyActDamiaoZeroTaskHandle = NULL;
  // MyActDamiaoZeroTaskHandle = osThreadNew(MyActDamiaoZeroTaskFunction, NULL, &MyActDamiaoZeroTask_attributes);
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
  * @brief  通信线程入口函数（ModeChangeTask）
  * @param  argument: 未使用
  * @retval None
  */
/* USER CODE END Header_ModeChangeTaskFunction */
/*
 * 通信任务线程（CommTask）
 * 作用：
 * 1) 维护 W5500 Socket 状态
 * 2) 处理中断标志并转发收到的数据
 * 3) 周期性发送字符串（调试/连通性确认）
 */
void ModeChangeTaskFunction(void *argument) {
    /* 通信任务主循环：固定周期轮询 */
    for(;;) {
        if (W5500_Present)
        {
        uint16_t rx_pending = 0U;

        W5500_Socket_Set();                                            // W5500端口初始化配置

        W5500_Interrupt_Process();                                     // W5500中断处理程序框架

        if (W5500_Interrupt)                                           // 处理W5500中断
        {
            W5500_Interrupt_Process();                                 // W5500中断处理程序框架
        }

        if (S0_State == (S_INIT | S_CONN))
        {
            /* Dual-trigger receive path:
               1) interrupt flag (S_RECEIVE)
               2) polling RX pending bytes (for missing/late interrupt cases) */
            rx_pending = Read_W5500_SOCK_2Byte(0, Sn_RX_RSR);
        }

        if (((S0_Data & S_RECEIVE) == S_RECEIVE) ||                    // 中断触发
            ((S0_State == (S_INIT | S_CONN)) && (rx_pending > 0U)))    // 轮询触发
        {
            S0_Data &= ~S_RECEIVE;
            Process_Socket_Data(0);                                    // W5500接收并发送接收到的数据
        }
        else if (W5500_Send_Delay_Counter >= 500)                      // 定时发送字符串
        {
            if ((S0_State == (S_INIT | S_CONN)) && (RC_NetControl_IsEnabled() == 0U))
            {
                S0_Data &= ~S_TRANSMITOK;
                memcpy(Tx_Buffer, "\r\n你好,优信电子!!!\r\n", 24);
                Write_SOCK_Data_Buffer(0, Tx_Buffer, 24);              // 指定Socket(0~7)发送数据处理
            }
            W5500_Send_Delay_Counter = 0;
        }
        }

        osDelay(COMM_TASK_PERIOD_MS);
    }
}

/* USER CODE BEGIN MotorControlTaskFunction */
/**
  * @brief  电机控制线程入口函数（MotorControlTask）
  * @param  argument: 未使用
  * @retval None
  */
/* USER CODE END Header_MotorControlTaskFunction */
/*
 * 电机控制主线程（ControlTask）
 * 每个周期执行顺序：
 * 1) 读取遥控器并更新模式
 * 2) 根据模式更新 电机和气缸的控制
 * 3) 计算底盘四轮目标速度（ID1~ID4）
 * 4) 写入 ID6~ID12 的目标角度
 * 5) 执行 3508 级联控制（角度环->速度环）
 */
void MotorControlTaskFunction(void *argument) {
    // 1. 底盘物理参数（根据实际机械结构填写，单位：m）
  #define WHEEL_RADIUS   0.076f   // 轮子半径
  #define WHEEL_ROT_RADIUS        0.347f        //旋转半径

  // 2. 控制参数（调试用，单位：转换系数）
  #define MAX_LINEAR_SPEED  3.0f   // 最大线速度（m/s，如前进/平移）
  #define MAX_ANGULAR_SPEED 2.0f   // 最大旋转角速度（rad/s）
  #define RC_MID            992    // 遥控器通道中点值

  // 3. 电机方向修正（1:正转，-1:反转，根据接线调整）
  const int8_t MOTOR_DIR[4] = {-1, -1, 1, 1};  // [左前, 右前, 左后, 右后]

  // 4. 遥控器通道映射（根据实际遥控器定义）
  #define CH_VX 2   // 前后速度通道（ch[2]）
  #define CH_VY 0   // 左右平移通道（ch[0]）
  #define CH_VW 3   // 遥控器旋转通道（ch[3]）

    TickType_t xLastWakeTime;
    TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS);

    xLastWakeTime = xTaskGetTickCount();
    uint8_t cube_lift_ref_inited = 0;      // ID6方块升降参考角是否已锁定（0未锁定，1已锁定）
    uint8_t weapon_ref_inited = 0;         // ID7武器模式参考角是否已锁定（0未锁定，1已锁定）
    uint8_t ch6_downstairs_trigger_latched = 0U; /* ch6=3 时仅触发一次 */
    uint8_t ch7_sync_trigger_latched = 0U;      /* ch7=3 触发一次（按 ch6 子模式分流） */
    uint8_t chassis_hold_ref_inited = 0U;       /* ch5=1,ch6=2 时锁定底盘四轮当前位置 */
    RC_InputSource_t last_input_source = RC_INPUT_SOURCE_SAFE;



    int32_t target_angle_MYACTUATOR = 0;   // 脉塔A4位置环目标角（单位0.01°，36000=360°，零点已预先设置）
    float vx, vy, vw;                  // 底盘三自由度速度（m/s, m/s, rad/s）
    float wheel_speed[4];              // 四个轮子的目标线速度（m/s）
    int16_t motor_target_speed[4];     // 四个电机的目标转速（dps）
    
    /* 控制主循环 */
    for(;;) {
        /* Step 1: 模式选择（ch5） */
        // 模式切换集中到控制任务中处理
        RC_InputSource_t input_source = RC_GetInputSource();
        uint8_t chassis_hold_enable = 0U;

        if (input_source != last_input_source)
        {
            AutoControl_ChannelEdgeDetect_Reset(4U);
            AutoControl_ChannelEdgeDetect_Reset(7U);
            ch6_downstairs_trigger_latched = 0U;
            ch7_sync_trigger_latched = 0U;
            chassis_hold_ref_inited = 0U;

            if (input_source == RC_INPUT_SOURCE_SAFE)
            {
                AutoControl_AbortAll();
            }
            last_input_source = input_source;
        }

        if (input_source == RC_INPUT_SOURCE_SAFE)
        {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);
        }

        if (input_source != RC_INPUT_SOURCE_SAFE)
        {
            if (RC_Receive_ch(5) == 1)
            {
                MODE = MODE_LIFT_CONTROL;
            }
            else if (RC_Receive_ch(5) == 3)
            {
                MODE = MODE_WEAPON;
            }
            else if (RC_Receive_ch(5) == 2)
            {
                MODE = MODE_CUBE;
            }
        }

        // PF执行器集中控制：
        // PF0=上下楼梯气缸，PF1=夹取武器头气缸，PF3=抽气泵，PF2初始化但闲置
        // ch4 仅在 1<->3 边沿变化时更新当前模式的输出状态
        {
            /* Step 2: PF执行器控制（ch4边沿触发，不同模式映射不同输出） */
            int16_t ch4_val = RC_Receive_ch(4);
            uint8_t ch4_edge = AutoControl_ChannelEdgeDetect_Update(4U, ch4_val);


            if (MODE == MODE_CUBE) {
                // 方块模式 -> 抽气泵(PF3)
                if (ch4_edge == AUTO_EDGE_RISING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_3, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2, GPIO_PIN_SET);
                } else if (ch4_edge == AUTO_EDGE_FALLING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_3, GPIO_PIN_RESET);
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2, GPIO_PIN_RESET);
                }
                
            } else if (MODE == MODE_WEAPON) {
                // 武器模式 -> 夹取武器头气缸(PF1)
                if (ch4_edge == AUTO_EDGE_RISING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_1, GPIO_PIN_SET);
                } else if (ch4_edge == AUTO_EDGE_FALLING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_1, GPIO_PIN_RESET);
                }
                
            } else if (MODE == MODE_LIFT_CONTROL) {
                // 升降模式 -> 上下楼梯气缸(PF0)
                if (ch4_edge == AUTO_EDGE_RISING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0, GPIO_PIN_SET);
                } else if (ch4_edge == AUTO_EDGE_FALLING) {
                    HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0, GPIO_PIN_RESET);
                }
                
            }

        }



        if(MODE == MODE_LIFT_CONTROL)  // 升降控制模式
        {
            cube_lift_ref_inited = 0;   // 离开方块控制逻辑后，清掉 ID6/脉塔那套参考初始化标志。
            weapon_ref_inited = 0;      // 离开武器控制逻辑后，清掉 ID7 参考初始化标志。
            int16_t ch7_val = RC_Receive_ch(7);  // 读取 ch7，用它触发“自动上楼”。
            int16_t ch6_val = RC_Receive_ch(6);  // 读取 ch6，用它触发“自动下楼”。
            uint8_t ch7_edge = AutoControl_ChannelEdgeDetect_Update(7U, ch7_val); // 只在 1->3 的边沿那一刻触发一次上楼流程。
            chassis_hold_enable = (ch6_val == 2) ? 1U : 0U;
            
            if (ch7_edge == AUTO_EDGE_RISING) {  // ch7 从 1 跳到 3，认定为“开始自动上楼”。
                AutoControl_RunLiftUntilHeightDrop(); // 这里只启动上楼状态机，不在这里阻塞执行整套动作。
            }
            if ((ch6_val == 3) && (ch6_downstairs_trigger_latched == 0U)) { // ch6 第一次进入 3 时，触发一次自动下楼。
                ch6_downstairs_trigger_latched = 1U; // 锁存触发标志，防止 ch6 一直等于 3 时重复触发。
                AutoControl_RunDownstairs();         // 启动下楼状态机。
            }
            else if (ch6_val != 3)
            {
                ch6_downstairs_trigger_latched = 0U; // 只要 ch6 离开 3，就允许下一次重新触发自动下楼。
            }
        }
        else if(MODE == MODE_CUBE)     // 方块控制模式
        {
            int16_t ch6_val = RC_Receive_ch(6); // 模式子通道：1=3508(ID6)控制，2=脉塔位置环控制
            int16_t ch7_val = RC_Receive_ch(7); // 触发同步任务通道：ch7=3 时可触发

            weapon_ref_inited = 0;


            //夹取高处方块的姿态动作
            if ((ch7_val == 3) && (ch7_sync_trigger_latched == 0U))
            {
                ch7_sync_trigger_latched = 1U;
                //上位机版本
                if (ch6_val == 0)
                {
                    AutoControl_RuninitialCubeGrabPose();
                }
                if (ch6_val == 1)
                {
                    AutoControl_RunHighCubeGrabPose();
                }
				if (ch6_val == 2)
                {
                    AutoControl_RunLowCubeGrabPose();
                }
				if (ch6_val == 3)
                {
                    AutoControl_RunTranCubeGrabPose();
                }
                if (ch6_val == 4)
                {
                    AutoControl_RunPutCubeGrabPose();
                }
                if (ch6_val == 5)
                {
                    AutoControl_RunPUTmidCubeGrabPose();
                }
                //遥控器测试版本
                // if (ch6_val == 0)
                // {
                //     AutoControl_RuninitialCubeGrabPose();
                // }
                // if (ch6_val == 1)
                // {
                //     AutoControl_RunHighCubeGrabPose();
                // }
				// if (ch6_val == 2)
                // {
                //     AutoControl_RunTranCubeGrabPose();
                // }
				// if (ch6_val == 3)
                // {
                //     AutoControl_RunPutCubeGrabPose();
                // }
                // if (ch6_val == 4)
                // {
                //     AutoControl_RunLowCubeGrabPose();
                // }
            }
            else if (ch7_val != 3)
            {
                ch7_sync_trigger_latched = 0U;
            }

        }
        else if(MODE == MODE_WEAPON) { // 夹取武器模式：ID7多圈位置环
            cube_lift_ref_inited = 0;
            ch7_sync_trigger_latched = 0U;

            if(weapon_ref_inited == 0){
                // 进入武器模式时锁定当前角度，避免目标角突变
                target_angleID7 = (int32_t)(motor3508_group.motors[6].total_ecd * 360.0f / ENCODER_MAX);
                
                weapon_ref_inited = 1;
            }

            {
                int16_t ch1_val = RC_Receive_ch(1);
                if(ch1_val > 0){
                    target_angleID7 = ID7_TARGET_ECD_Y;
                } else if(ch1_val < -0){
                    target_angleID7 = 0;
                }
            }
        }else{
            cube_lift_ref_inited = 0;
            weapon_ref_inited = 0;
            ch7_sync_trigger_latched = 0U;
        }
        /* MYACT target is written only by AutoControl sync task. */

        // --------------------------
        // 步骤1：读取遥控器通道并映射为vx、vy、vw
        // --------------------------
        {
            float rc_vx = (RC_Receive_ch(CH_VX) - 0) / 600.0f;  // 前后比例（-1~1）
            float rc_vy = (RC_Receive_ch(CH_VY) - 0) / 600.0f;  // 左右平移比例（-1~1）
            int16_t yaw_target_cdeg = g_host_target_yaw_cdeg; // 来自上位机的目标航向角
            uint32_t net_age_ms = NetCtrl_GetAgeMs();
            float pid_vw_cmd = 0.0f;
            int16_t yaw_err_abs_cdeg;
            float linear_mag;
            float blend;
            float vw_limit;

            /* 可调参数（平移 + 锁航向）：建议只调这里 */
            const int16_t yaw_lock_err_deadband_cdeg = 8;    // 航向误差死区(0.08°)
            const float yaw_lock_vw_limit_idle = 3.50f;      // 低平移时航向修正上限(rad/s)
            const float yaw_lock_vw_limit_move = 2.45f;      // 高平移时航向修正上限(rad/s)
            const float yaw_lock_move_blend_start = 0.08f;   // 平移幅值起点：稍微开始平移就提前收紧航向修正
            const float yaw_lock_move_blend_full = 0.60f;    // 平移幅值终点：中等平移时就完全使用 MOVE 上限
            const float yaw_lock_pid_dt_s = 0.01f;           // PID离散周期(s)，需与任务周期一致
            const int16_t yaw_lock_min_output_err_cdeg = 100; // 小角度补偿窗口上限(1.0°)
            const int16_t yaw_lock_mid_output_err_cdeg = 500; // 中小角度补偿窗口上限(5.0°)
            const float yaw_lock_vw_min = 0.08f;             // 小角度最小修正角速度(rad/s)
            const float yaw_lock_vw_near_limit = 0.16f;      // 小角度区最大修正角速度(rad/s)
            const float yaw_lock_vw_mid_min = 0.22f;         // 1°~5° 区间最小修正角速度(rad/s)
            const float yaw_lock_vw_mid_limit = 0.32f;       // 1°~5° 区间最大修正角速度(rad/s)

            //航向角pid超时保护
            if (net_age_ms <= NET_CTRL_TIMEOUT_MS) {
                IMU_PID_SetTargetCdeg(yaw_target_cdeg);
                pid_vw_cmd = -IMU_PID_UpdateYaw(NetCtrl_GetYawRaw(), yaw_lock_pid_dt_s);

                yaw_err_abs_cdeg = IMU_PID_GetLastErrorCdeg();
                if (yaw_err_abs_cdeg < 0) {
                    yaw_err_abs_cdeg = (int16_t)(-yaw_err_abs_cdeg);
                }
                if (yaw_err_abs_cdeg < yaw_lock_err_deadband_cdeg) {
                    pid_vw_cmd = 0.0f;
                } else if (yaw_err_abs_cdeg <= yaw_lock_min_output_err_cdeg) {
                    if ((pid_vw_cmd > 0.0f) && (pid_vw_cmd < yaw_lock_vw_min)) {
                        pid_vw_cmd = yaw_lock_vw_min;
                    } else if ((pid_vw_cmd < 0.0f) && (pid_vw_cmd > -yaw_lock_vw_min)) {
                        pid_vw_cmd = -yaw_lock_vw_min;
                    }
                    if (pid_vw_cmd > yaw_lock_vw_near_limit) {
                        pid_vw_cmd = yaw_lock_vw_near_limit;
                    } else if (pid_vw_cmd < -yaw_lock_vw_near_limit) {
                        pid_vw_cmd = -yaw_lock_vw_near_limit;
                    }
                } else if (yaw_err_abs_cdeg <= yaw_lock_mid_output_err_cdeg) {
                    if ((pid_vw_cmd > 0.0f) && (pid_vw_cmd < yaw_lock_vw_mid_min)) {
                        pid_vw_cmd = yaw_lock_vw_mid_min;
                    } else if ((pid_vw_cmd < 0.0f) && (pid_vw_cmd > -yaw_lock_vw_mid_min)) {
                        pid_vw_cmd = -yaw_lock_vw_mid_min;
                    }
                    if (pid_vw_cmd > yaw_lock_vw_mid_limit) {
                        pid_vw_cmd = yaw_lock_vw_mid_limit;
                    } else if (pid_vw_cmd < -yaw_lock_vw_mid_limit) {
                        pid_vw_cmd = -yaw_lock_vw_mid_limit;
                    }
                }
            } else {
                IMU_PID_SetTargetCdeg(0);
                IMU_PID_Reset();
                pid_vw_cmd = 0.0f;
            }
            // 映射为实际速度（乘以最大速度限制）
            vx = rc_vx * MAX_LINEAR_SPEED;    // 前后速度（正：前，负：后）
            vy = rc_vy * MAX_LINEAR_SPEED;    // 左右平移速度（正：右，负：左）
            // 平移越大，允许的航向修正越小，避免“平移像旋转”
            linear_mag = sqrtf(rc_vx * rc_vx + rc_vy * rc_vy);
            if (linear_mag > 1.0f) {
                linear_mag = 1.0f;
            }
            if (linear_mag <= yaw_lock_move_blend_start) {
                blend = 0.0f;
            } else if (linear_mag >= yaw_lock_move_blend_full) {
                blend = 1.0f;
            } else {
                blend = (linear_mag - yaw_lock_move_blend_start) /
                        (yaw_lock_move_blend_full - yaw_lock_move_blend_start);
            }

            vw_limit = yaw_lock_vw_limit_idle +
                       (yaw_lock_vw_limit_move - yaw_lock_vw_limit_idle) * blend;

            vw = pid_vw_cmd;
            if (vw > vw_limit) {
                vw = vw_limit;
            } else if (vw < -vw_limit) {
                vw = -vw_limit;
            }

            if (input_source == RC_INPUT_SOURCE_RC) {
                float rc_vw = (RC_Receive_ch(CH_VW) - 0) / 600.0f;  // 遥控器旋转比例（-1~1）
                vw = rc_vw * MAX_LINEAR_SPEED / WHEEL_ROT_RADIUS;   // 与前进共用同一轮速映射
            }
        }

        AutoControl_Process();
        //自动下楼梯接管程序
        {
            int16_t auto_chassis_speed;
            if (AutoControl_GetChassisSpeedCmd(&auto_chassis_speed) != 0U)
            {
                const float WHEEL_CIRCUMFERENCE = 2 * 3.14159f * WHEEL_RADIUS;
                vx = (float)auto_chassis_speed * WHEEL_CIRCUMFERENCE / 360.0f;
                vy = 0.0f;
            }
        }

        // --------------------------
        // 步骤2：计算四个轮子的目标线速度（m/s）
        // --------------------------
        wheel_speed[0] = vx + vy + vw * WHEEL_ROT_RADIUS;  // 左前
        wheel_speed[1] = vx - vy + vw * WHEEL_ROT_RADIUS;  // 右前
        wheel_speed[2] = vx - vy - vw * WHEEL_ROT_RADIUS;  // 左后
        wheel_speed[3] = vx + vy - vw * WHEEL_ROT_RADIUS;  // 右后

        // --------------------------
        // 步骤3：将轮子线速度转换为电机转速（dps）
        // --------------------------
        {
            const float WHEEL_CIRCUMFERENCE = 2 * 3.14159f * WHEEL_RADIUS;  // 轮子周长(m)
            for(int i = 0; i < 4; i++)
            {
                motor_target_speed[i] = (int16_t)(wheel_speed[i] / WHEEL_CIRCUMFERENCE * 360.0f);
                motor_target_speed[i] *= MOTOR_DIR[i];

                if(motor_target_speed[i] > 6500) motor_target_speed[i] = 6500;
                else if(motor_target_speed[i] < -6500) motor_target_speed[i] = -6500;
            }
        }

        // ID 1-4
        if (chassis_hold_enable != 0U) {
            if (chassis_hold_ref_inited == 0U) {
                for (int i = 0; i < 4; i++) {
                    PID_HandleTypeDef *angle_pid = &motor3508_pid.angle_pid[i];
                    PID_HandleTypeDef *speed_pid = &motor3508_pid.speed_pid[i];
                    motor3508_group.motors[i].target_angle =
                        (int32_t)(motor3508_group.motors[i].total_ecd * 360.0f / ENCODER_MAX);
                    angle_pid->i_out = 0.0f;
                    angle_pid->error[0] = 0.0f;
                    angle_pid->error[1] = 0.0f;
                    angle_pid->error[2] = 0.0f;
                    speed_pid->i_out = 0.0f;
                    speed_pid->error[0] = 0.0f;
                    speed_pid->error[1] = 0.0f;
                    speed_pid->error[2] = 0.0f;
                }
                chassis_hold_ref_inited = 1U;
            }

            for (int i = 0; i < 4; i++) {
                Motor3508_HandleTypeDef *motor = &motor3508_group.motors[i];
                PID_HandleTypeDef *angle_pid = &motor3508_pid.angle_pid[i];
                PID_HandleTypeDef *speed_pid = &motor3508_pid.speed_pid[i];
                int32_t feedback_angle = (int32_t)(motor->total_ecd * 360.0f / ENCODER_MAX);
                float speed_target = Motor3508_AnglePID_Calc(angle_pid, motor->target_angle, feedback_angle);

                if (fabsf(angle_pid->error[0]) < 4.0f) {
                    motor->target_speed = 0;
                    speed_pid->i_out = 0.0f;
                    speed_pid->error[0] = 0.0f;
                    speed_pid->error[1] = 0.0f;
                    speed_pid->error[2] = 0.0f;
                } else {
                    motor->target_speed = (int16_t)speed_target;
                }
            }
        } else {
            chassis_hold_ref_inited = 0U;
            motor3508_group.motors[0].target_speed = motor_target_speed[0];  // ID1
            motor3508_group.motors[1].target_speed = motor_target_speed[1];  // ID2
            motor3508_group.motors[2].target_speed = motor_target_speed[2];  // ID3
            motor3508_group.motors[3].target_speed = motor_target_speed[3];  // ID4
        }

         // ch[1]仅在升降模式控制ID5，自动上/下楼运行时不覆盖自动速度
        if (AutoControl_IsMotionRunning() != 0U) {
            /* ID5 is controlled by AutoControl_Process(). */
        } else if (MODE == MODE_LIFT_CONTROL) {
            int16_t ch1_val = RC_Receive_ch(1);
            int16_t m5_target = (int16_t)(ch1_val * (5000.0f / 600.0f));
            if (m5_target > 5000) m5_target = 5000;
            else if (m5_target < -5000) m5_target = -5000;
          motor3508_group.motors[4].target_speed = m5_target;  // ID5
        } else {
            motor3508_group.motors[4].target_speed = 0;
        } 

        // ID6-ID12角度控制
        // ID6 target is written only by AutoControl sync task.
        motor3508_group.motors[6].target_angle = target_angleID7;  // ID7 (CAN2 ID=1)
        motor3508_group.motors[7].target_angle = target_angleID8;  // ID8 (CAN2 ID=2)
        motor3508_group.motors[8].target_angle = target_angleID9;
        motor3508_group.motors[9].target_angle = target_angleID10;
        motor3508_group.motors[10].target_angle = target_angleID11;
        motor3508_group.motors[11].target_angle = target_angleID12;

        
        // 5-12
        for (int i = 5; i < MOTOR_LOGIC_COUNT; i++) {
            motor3508_group.motors[i].target_speed = 0;
        }
        Motor3508_AngleControl();
        Motor3508_SpeedControl();

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
  /* USER CODE END MotorControlTaskFunction */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
  * @brief  气压传感器任务函数
  * @param  argument: 未使用
  * @retval None
  */
void PressureSensorTaskFunction(void *argument)
{
    // 这里如果传感器需要初始化，可以调用一次 MX_I2C1_Init(); 
    // 但通常已经在 main.c 初始化过了

    for(;;)
    {
        // 1. 等待传感器转换完成
        // 注意：内部已适配 osDelay，不会占用 CPU
        if (xgzp6847_wait() == 0) 
        {
            // 2. 读取压力和温度并更新全局变量
            g_current_pressure = xgzp6847_read_pressure();
            g_current_temperature = xgzp6847_read_temperature();
          
			/* keep silent: monitor task prints NET yaw only */
            // 3. 可以在这里添加吸盘判定逻辑
            // 比如：如果压力小于 -60kPa，点亮一个 LED 或设置一个标志位
        }
        else 
        {
            // 如果通讯失败，打印报错（建议不要刷太快）
          
        }

        // 4. 控制采样频率，建议 50ms - 100ms 测一次，吸盘应用足够了
        osDelay(100); 
    }
}

/*
 * 脉塔+达妙零点设置任务：
 * 1) 监视 ch8
 * 2) 当 ch8 从非 3 切换到 3 时，触发一次“当前位置写零点”
 * 3) 顺序执行 MyAct Stop -> MyAct SetZero -> Damiao SetZero -> MyAct Reset -> A4(0)
 */
void MyActDamiaoZeroTaskFunction(void *argument)
{
    int16_t ch8_last = RC_Receive_ch(8);

    for (;;)
    {
        int16_t ch8_now = RC_Receive_ch(8);

        if ((ch8_last != 3) && (ch8_now == 3))
        {
            g_myactuator_zeroing_in_progress = 1U;

            // printf("[MYACT] ch8=3，开始将当前位置写为零点\r\n");

            CAN2_Send_MYACTUATOR_StopCmd();
            osDelay(20);

            CAN2_Send_MYACTUATOR_SetCurrentPositionAsZeroCmd();
            osDelay(50);

            CAN2_Send_DAMIAO_SetCurrentPositionAsZeroCmd(DAMIAO_MOTOR_CAN_ID);
            osDelay(20);

            CAN2_Send_MYACTUATOR_SystemResetCmd();
            osDelay(800);

            CAN2_Send_MYACTUATOR_AbsolutePosition_ClosedLoop_ControlCmd(0, 5);
            g_myactuator_zero_target_reset_request = 1U;

            g_myactuator_zeroing_in_progress = 0U;
            // printf("[MYACT] 零点写入完成\r\n");
        }

        ch8_last = ch8_now;
        osDelay(20);
    }
}

void DMid6MyActInitTaskFunction(void *argument)
{
    (void)argument;
    /* 上电后等待通信稳定，再触发一次三电机零点保持任务 */
    osDelay(DMID6_MYACT_INIT_DELAY_MS);
    AutoControl_RunID6AndMyActToTarget(
        0,                      // ID6 target ecd
        0,                      // MYACT target cdeg
        (uint16_t)MYACTUATOR_WEAPON_MAX_SPEED,
        1U,                     // enable DAMIAO
        DAMIAO_MOTOR_CAN_ID,
        DAMIAO_ZERO_TARGET_ANGLE,
        DAMIAO_ZERO_MAX_SPEED
    );
    osThreadExit();
}
/* USER CODE END Application */

/*
 * 系统监控线程（MonitorTask）
 * 作用：
 * 1) 周期打印遥控器通道值
 * 2) 周期打印 TinyF 测距与置信度
 * 3) 后续在这里我可能会增加一些保护电机的措施
 */
void SystemMonitorTaskFunction(void *argument)
{
	/////////////////////////
//	 printf("=== 系统启动 CAN 状态 ===\n");
//    Simple_CAN_Check();
  ///////////////////////////
  /* USER CODE BEGIN SystemMonitorTaskFunction */
  for(;;)
  {

	    /* 当前只打印“距离上次接收数据的间隔”，用于调整超时阈值 */
	    {
            printf("t1:%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                   (int)motor3508_group.motors[0].target_speed,
                   (int)motor3508_group.motors[1].target_speed,
                   (int)motor3508_group.motors[2].target_speed,
                   (int)motor3508_group.motors[3].target_speed,
                   (int)motor3508_group.motors[0].speed,
                   (int)motor3508_group.motors[1].speed,
                   (int)motor3508_group.motors[2].speed,
                   (int)motor3508_group.motors[3].speed);

            // uint32_t now_ms = HAL_GetTick();
            // uint8_t ir3_online = ((tinyf3_last_update_ms != 0U) &&
            //                       ((uint32_t)(now_ms - tinyf3_last_update_ms) <= IR_SENSOR_OFFLINE_TIMEOUT_MS)) ? 1U : 0U;
            // uint8_t ir6_online = ((tinyf6_last_update_ms != 0U) &&
            //                       ((uint32_t)(now_ms - tinyf6_last_update_ms) <= IR_SENSOR_OFFLINE_TIMEOUT_MS)) ? 1U : 0U;
            // int16_t ir3_mm = (ir3_online != 0U) ? (int16_t)tinyf3_distance : -1;
            // int16_t ir6_mm = (ir6_online != 0U) ? (int16_t)tinyf6_distance : -1;
            // const char *net_state = ((W5500_Present != 0U) && (S0_State == (S_INIT | S_CONN))) ?
            //                         "\xE5""\xB7""\xB2""\xE8""\xBF""\x9E""\xE6""\x8E""\xA5" :
            //                         "\xE6""\x9C""\xAA""\xE8""\xBF""\x9E""\xE6""\x8E""\xA5";

            // printf("ir:%d,%d ch:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d net:%s\r\n",
            //        (int)ir3_mm, (int)ir6_mm,
            //        (int)RC_Receive_ch(0), (int)RC_Receive_ch(1),
            //        (int)RC_Receive_ch(2), (int)RC_Receive_ch(3),
            //        (int)RC_Receive_ch(4), (int)RC_Receive_ch(5),
            //        (int)RC_Receive_ch(6), (int)RC_Receive_ch(7),
            //        (int)RC_Receive_ch(8), (int)RC_Receive_ch(9),
            //        net_state);

        }
        //   {
        //       int32_t myact_angle_cdeg = 0;
        //       uint8_t myact_angle_valid;

        //       CAN2_Send_MYACTUATOR_ReadMultiTurnAngleCmd();
        //       myact_angle_valid = CAN2_Get_MYACTUATOR_MultiTurnAngle(&myact_angle_cdeg);

        //       if (myact_angle_valid != 0U) {
        //           printf("ID6 total_ecd new:%ld | MYACT angle:%ld(0.01deg)\r\n",
        //                  (long)motor3508_group.motors[5].total_ecd,
        //                  (long)myact_angle_cdeg);
        //       } else {
        //           printf("ID6 total_ecd:%ld | MYACT angle:NA\r\n",
        //                  (long)motor3508_group.motors[5].total_ecd);
        //       }
        //   }

	    osDelay(MONITOR_TASK_PERIOD_MS);
  }
  /* USER CODE END SystemMonitorTaskFunction */
}
