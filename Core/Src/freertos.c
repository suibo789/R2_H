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
#include "comm_can.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    MODE_LIFT_CONTROL = 1,  // 升降模式
    MODE_CUBE = 2,          // 夹取方块模式
    MODE_WEAPON = 3         // 夹取武器模式
} SystemMode;

typedef struct {
    uint8_t cube_lift_ref_inited;           // ID6吸盘升降电机方块模式参考角是否已锁定
    uint8_t weapon_ref_inited;              // ID7武器头夹爪抬升电机参考角是否已锁定
    uint8_t ch7_sync_trigger_latched;       // ch7=3 时姿态同步只触发一次
    uint8_t chassis_hold_ref_inited;        // ch5=1,ch6=2 时底盘锁角参考是否已锁定
    RC_InputSource_t last_input_source;     // 上一周期输入源
} MotorControlState;

typedef struct {
    float vx;  // 底盘前后速度(m/s)
    float vy;  // 底盘左右平移速度(m/s)
    float vw;  // 底盘旋转角速度(rad/s)
} ChassisVelocityCmd;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR6_CUBE_ANGLE_STEP         6         // 方块模式下 ID6吸盘升降电机每周期目标角增量(停用)
#define MOTOR7_WEAPON_ANGLE_STEP       50        // 武器模式下 ID7武器头夹爪抬升电机每周期目标角增量(停用)
#define MYACTUATOR_WEAPON_ANGLE_STEP   40        // 脉塔 A4 每 10ms 目标角增量(0.01度)
#define MYACTUATOR_WEAPON_MAX_SPEED    60        // 脉塔 A4 绝对位置指令最大速度(dps)
#define DAMIAO_MOTOR_CAN_ID            0x01U     // 达妙电机 CAN 标准帧 ID
#define DAMIAO_ZERO_MAX_SPEED          5.0f      // 达妙回零最大速度(rad/s)
#define DMID6_MYACT_INIT_DELAY_MS      500U      // 上电后延迟触发 ID6吸盘升降电机/脉塔/达妙零点保持(ms)
#define MOTOR4305_CAN_ID               0x03U     // 4305 标准帧 ID
#define CONTROL_TASK_PERIOD_MS         10U       // 电机控制任务周期(ms)
#define COMM_TASK_PERIOD_MS            10U       // 通信任务周期(ms)
#define MONITOR_TASK_PERIOD_MS         20U       // 监控打印任务周期(ms)
#define NET_CTRL_TIMEOUT_MS            500U      // 上位机网络控制超时阈值(ms)
#define IR_SENSOR_OFFLINE_TIMEOUT_MS   500U      // 红外传感器离线判断阈值(ms)
#define DMIMU_CAN_ID                   0x01U     // 发送给 IMU 的命令目标 ID
#define DMIMU_MST_ID                   0x11U     // IMU 返回给主控的回包 ID
#define DMIMU_CAN_HANDLE               (&hcan2)  // IMU 使用的 CAN 口句柄
#define ID7_TARGET_ECD_Y               6000      // ID7武器头夹爪抬升电机对接位 total_ecd 标定值
#define ID7_TARGET_ECD_X               0         // ID7武器头夹爪抬升电机初始位 total_ecd 标定值

#define WHEEL_RADIUS                   0.076f    // 底盘轮子半径(m)
#define WHEEL_ROT_RADIUS               0.347f    // 底盘旋转半径(m)
#define WHEEL_CIRCUMFERENCE            (2.0f * 3.14159f * WHEEL_RADIUS) // 轮子周长(m)
#define MAX_LINEAR_SPEED               3.0f      // 最大线速度(m/s)
#define MAX_ANGULAR_SPEED              2.0f      // 最大旋转角速度(rad/s，保留调试用)
#define RC_MID                         992       // 遥控器通道中点值
#define RC_STICK_FULL_SCALE            600.0f    // 摇杆满量程映射基准
#define CH_VX                          2U        // 前后速度通道
#define CH_VY                          0U        // 左右平移通道
#define CH_VW                          3U        // 遥控器旋转通道
#define CHASSIS_MOTOR_COUNT            4U        // 底盘电机数量(ID1-ID4)
#define CHASSIS_SPEED_LIMIT_DPS        6500      // 底盘电机目标速度限幅(dps)
#define ID5_SPEED_LIMIT_DPS            5000      // ID5小轮电机速度限幅(dps)

#define YAW_LOCK_ERR_DEADBAND_CDEG     8         // 航向误差死区(0.08度)
#define YAW_LOCK_VW_LIMIT_IDLE         3.50f     // 低平移时航向修正上限(rad/s)
#define YAW_LOCK_VW_LIMIT_MOVE         2.45f     // 高平移时航向修正上限(rad/s)
#define YAW_LOCK_MOVE_BLEND_START      0.08f     // 平移幅值起始混合点
#define YAW_LOCK_MOVE_BLEND_FULL       0.60f     // 平移幅值完全混合点
#define YAW_LOCK_PID_DT_S              0.01f     // 航向 PID 离散周期(s)
#define YAW_LOCK_MIN_OUTPUT_ERR_CDEG   100       // 小角度补偿窗口上限(1度)
#define YAW_LOCK_MID_OUTPUT_ERR_CDEG   500       // 中小角度补偿窗口上限(5度)
#define YAW_LOCK_VW_MIN                0.08f     // 小角度最小修正角速度(rad/s)
#define YAW_LOCK_VW_NEAR_LIMIT         0.16f     // 小角度区最大修正角速度(rad/s)
#define YAW_LOCK_VW_MID_MIN            0.22f     // 1~5度区间最小修正角速度(rad/s)
#define YAW_LOCK_VW_MID_LIMIT          0.32f     // 1~5度区间最大修正角速度(rad/s)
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
volatile int32_t target_angleID6 = 0;  // ID6吸盘升降电机目标角
volatile int32_t target_angleID7 = 0;  // ID7武器头夹爪抬升电机目标角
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
SystemMode MODE = MODE_LIFT_CONTROL;//初始化为升降模式
static const int8_t CHASSIS_MOTOR_DIR[CHASSIS_MOTOR_COUNT] = {-1, -1, 1, 1}; // 底盘电机方向修正[左前,右前,左后,右后]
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

osThreadId_t Motor4305ZeroTaskHandle;
const osThreadAttr_t Motor4305ZeroTask_attributes = {
  .name = "Motor4305Zero",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void MotorControl_ResetPidState(PID_HandleTypeDef *pid);
static int32_t MotorControl_GetMotorAngleDeg(const Motor3508_HandleTypeDef *motor);
static void MotorControl_HandleInputSource(MotorControlState *state, RC_InputSource_t input_source);
static void MotorControl_UpdateMode(RC_InputSource_t input_source);
static void MotorControl_UpdatePfActuators(void);
static uint8_t MotorControl_RunModeActions(MotorControlState *state);
static uint8_t MotorControl_RunLiftMode(MotorControlState *state);
static void MotorControl_RunCubeMode(MotorControlState *state);
static void MotorControl_RunWeaponMode(MotorControlState *state);
static void Chassis_CalcVelocity(RC_InputSource_t input_source, ChassisVelocityCmd *cmd);
static void Chassis_ApplyAutoOverride(ChassisVelocityCmd *cmd);
static void Chassis_CalcMotorTargetSpeed(const ChassisVelocityCmd *cmd, int16_t target_speed[CHASSIS_MOTOR_COUNT]);
static void Chassis_UpdateMotors(const int16_t target_speed[CHASSIS_MOTOR_COUNT],
                                 uint8_t hold_enable,
                                 MotorControlState *state);
static void MotorControl_UpdateID5(void);
static void MotorControl_UpdateAngleTargets(void);
static void MotorControl_Run3508Control(void);
/* USER CODE END FunctionPrototypes */

void ModeChangeTaskFunction(void *argument);
void MotorControlTaskFunction(void *argument);
void SystemMonitorTaskFunction(void *argument); 
void PressureSensorTaskFunction(void *argument); 
void MyActDamiaoZeroTaskFunction(void *argument);
void DMid6MyActInitTaskFunction(void *argument);
void Motor4305ZeroTaskFunction(void *argument);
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

  /* 临时关闭上电自动零点保持任务，方便手动设置脉塔/达妙零点。 */
//   DMid6MyActInitTaskHandle = NULL;
  DMid6MyActInitTaskHandle = osThreadNew(DMid6MyActInitTaskFunction, NULL, &DMid6MyActInitTask_attributes);

  /* 使能手动零点设置任务：ch8 上升到 3 时写入脉塔/达妙当前位置零点。 */
//   MyActDamiaoZeroTaskHandle = osThreadNew(MyActDamiaoZeroTaskFunction, NULL, &MyActDamiaoZeroTask_attributes);
    MyActDamiaoZeroTaskHandle = NULL;

  /* 4305 手动零点设置任务：ch8 上升到 3 时写当前位置为零点。 */
  Motor4305ZeroTaskHandle = NULL;// osThreadNew(Motor4305ZeroTaskFunction, NULL, &Motor4305ZeroTask_attributes);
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
    uint16_t rx_pending = 0U;

    (void)argument;

    /* 通信任务主循环：固定周期轮询 */
    for(;;) {
        rx_pending = 0U;

        if (W5500_Present) {
            W5500_Socket_Set();                                        // W5500端口初始化配置

            W5500_Interrupt_Process();                                 // W5500中断处理程序框架

            if (W5500_Interrupt) {                                     // 处理W5500中断
                W5500_Interrupt_Process();                             // W5500中断处理程序框架
            }

            if (S0_State == (S_INIT | S_CONN)) {
                /* Dual-trigger receive path:
                   1) interrupt flag (S_RECEIVE)
                   2) polling RX pending bytes (for missing/late interrupt cases) */
                rx_pending = Read_W5500_SOCK_2Byte(0, Sn_RX_RSR);
            }

            if (((S0_Data & S_RECEIVE) == S_RECEIVE) ||                // 中断触发
                ((S0_State == (S_INIT | S_CONN)) && (rx_pending > 0U))) // 轮询触发
            {
                S0_Data &= ~S_RECEIVE;
                Process_Socket_Data(0);                                // W5500接收并发送接收到的数据
            } else if (W5500_Send_Delay_Counter >= 500) {              // 定时发送字符串
                if ((S0_State == (S_INIT | S_CONN)) && (RC_NetControl_IsEnabled() == 0U)) {
                    S0_Data &= ~S_TRANSMITOK;
                    memcpy(Tx_Buffer, "\r\n你好,优信电子!!!\r\n", 24);
                    Write_SOCK_Data_Buffer(0, Tx_Buffer, 24);          // 指定Socket(0~7)发送数据处理
                }
                W5500_Send_Delay_Counter = 0;
            }
        }

        osDelay(COMM_TASK_PERIOD_MS);
    }
}

/* USER CODE BEGIN MotorControlTaskFunction */
/**
  * @brief  电机控制任务辅助函数
  * @note   按输入源、模式动作、底盘计算、3508输出拆分主循环。
  */
/* USER CODE END Header_MotorControlTaskFunction */
/*
 * 清空单个 PID 的积分项和三次误差缓存。
 * 用于切换锁角/到达小误差区时，避免速度环或角度环残留输出造成回跳。
 */
static void MotorControl_ResetPidState(PID_HandleTypeDef *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->i_out = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
}

/*
 * 将 3508 累计编码器值换算成多圈机械角度。
 * 返回单位为“度”，供 3508 角度环 target_angle/feedback 使用。
 */
static int32_t MotorControl_GetMotorAngleDeg(const Motor3508_HandleTypeDef *motor)
{
    if (motor == NULL) {
        return 0;
    }

    return (int32_t)(motor->total_ecd * 360.0f / ENCODER_MAX);
}

/*
 * 处理输入源切换带来的状态复位。
 * 输入源变化时清边沿检测和一次性触发锁存；进入 SAFE 时停止自动动作并关闭 PF0/PF1/PF3。
 */
static void MotorControl_HandleInputSource(MotorControlState *state, RC_InputSource_t input_source)
{
    if (state == NULL) {
        return;
    }

    if (input_source != state->last_input_source) {
        AutoControl_ChannelEdgeDetect_Reset(4U);
        AutoControl_ChannelEdgeDetect_Reset(7U);
        state->ch7_sync_trigger_latched = 0U;
        state->chassis_hold_ref_inited = 0U;

        if (input_source == RC_INPUT_SOURCE_SAFE) {
            AutoControl_AbortAll();
        }

        state->last_input_source = input_source;
    }

    if (input_source == RC_INPUT_SOURCE_SAFE) {
        HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);
    }
}

/*
 * 根据 ch5 更新整机工作模式。
 * ch5=1 为升降模式，ch5=2 为方块模式，ch5=3 为武器模式；SAFE 下保持原模式不切换。
 */
static void MotorControl_UpdateMode(RC_InputSource_t input_source)
{
    int16_t ch5_val;

    if (input_source == RC_INPUT_SOURCE_SAFE) {
        return;
    }

    ch5_val = RC_Receive_ch(5);
    if (ch5_val == 1) {
        MODE = MODE_LIFT_CONTROL;
    } else if (ch5_val == 3) {
        MODE = MODE_WEAPON;
    } else if (ch5_val == 2) {
        MODE = MODE_CUBE;
    }
}

/*
 * 根据当前 MODE 和 ch4 边沿控制 PF 执行器。
 * 方块模式控制 PF3/PF2 抽气泵，武器模式控制 PF1，升降模式控制 PF0。
 */
static void MotorControl_UpdatePfActuators(void)
{
    int16_t ch4_val = RC_Receive_ch(4);
    uint8_t ch4_edge = AutoControl_ChannelEdgeDetect_Update(4U, ch4_val);

    if (MODE == MODE_CUBE) {
        if (ch4_edge == AUTO_EDGE_RISING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_2, GPIO_PIN_SET);
        } else if (ch4_edge == AUTO_EDGE_FALLING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_2, GPIO_PIN_RESET);
        }
    } else if (MODE == MODE_WEAPON) {
        if (ch4_edge == AUTO_EDGE_RISING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
        } else if (ch4_edge == AUTO_EDGE_FALLING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
        }
    } else if (MODE == MODE_LIFT_CONTROL) {
        if (ch4_edge == AUTO_EDGE_RISING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
        } else if (ch4_edge == AUTO_EDGE_FALLING) {
            HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
        }
    }
}

/*
 * 分发当前模式的周期动作，并返回是否启用底盘锁角。
 * 升降模式可能返回 ch6=2 的底盘锁角请求；方块/武器模式只执行各自动作。
 */
static uint8_t MotorControl_RunModeActions(MotorControlState *state)
{
    uint8_t chassis_hold_enable = 0U;

    if (state == NULL) {
        return 0U;
    }

    if (MODE == MODE_LIFT_CONTROL) {
        chassis_hold_enable = MotorControl_RunLiftMode(state);
    } else if (MODE == MODE_CUBE) {
        MotorControl_RunCubeMode(state);
    } else if (MODE == MODE_WEAPON) {
        MotorControl_RunWeaponMode(state);
    } else {
        state->cube_lift_ref_inited = 0U;
        state->weapon_ref_inited = 0U;
        state->ch7_sync_trigger_latched = 0U;
    }

    return chassis_hold_enable;
}

/*
 * 执行升降模式逻辑。
 * ch6=1 且 ch7 上升沿触发自动上楼；ch6=3 且 ch7 上升沿触发自动下楼；ch6=2 使能底盘四轮锁角。
 */
static uint8_t MotorControl_RunLiftMode(MotorControlState *state)
{
    int16_t ch7_val = RC_Receive_ch(7);
    int16_t ch6_val = RC_Receive_ch(6);
    uint8_t ch7_edge = AutoControl_ChannelEdgeDetect_Update(7U, ch7_val);
    uint8_t chassis_hold_enable = (ch6_val == 2) ? 1U : 0U;

    state->cube_lift_ref_inited = 0U;
    state->weapon_ref_inited = 0U;

    if (ch7_edge == AUTO_EDGE_RISING) {
        if (ch6_val == 1) {
            AutoControl_RunLiftUntilHeightDrop();
        } else if (ch6_val == 3) {
            AutoControl_RunDownstairs();
        }
    }

    return chassis_hold_enable;
}

/*
 * 执行方块模式姿态动作。
 * ch7=3 作为一次性触发，按 ch6 的档位选择初始/高位/低位/转运/放置等 AutoControl 姿态。
 */
static void MotorControl_RunCubeMode(MotorControlState *state)
{
    int16_t ch6_val = RC_Receive_ch(6);
    int16_t ch7_val = RC_Receive_ch(7);

    state->weapon_ref_inited = 0U;

    if ((ch7_val == 3) && (state->ch7_sync_trigger_latched == 0U)) {
        state->ch7_sync_trigger_latched = 1U;

        if (ch6_val == 0) {
            AutoControl_RuninitialCubeGrabPose();
        } else if (ch6_val == 1) {
            AutoControl_RunHighCubeGrabPose();
        } else if (ch6_val == 2) {
            AutoControl_RunLowCubeGrabPose();
        } else if (ch6_val == 3) {
            AutoControl_RunTranCubeGrabPose();
        } else if (ch6_val == 4) {
            AutoControl_RunPutCubeGrabPose();
        } else if (ch6_val == 5) {
            AutoControl_RunPUTmidCubeGrabPose();
        }
    } else if (ch7_val != 3) {
        state->ch7_sync_trigger_latched = 0U;
    }
}

/*
 * 执行武器模式 ID7武器头夹爪抬升电机位置控制。
 * 首次进入先锁定 ID7武器头夹爪抬升电机当前角度，之后用 ch1 正/负选择对接位或初始位目标角。
 */
static void MotorControl_RunWeaponMode(MotorControlState *state)
{
    int16_t ch1_val = RC_Receive_ch(1);

    state->cube_lift_ref_inited = 0U;
    state->ch7_sync_trigger_latched = 0U;

    if (state->weapon_ref_inited == 0U) {
        target_angleID7 = MotorControl_GetMotorAngleDeg(&motor3508_group.motors[6]);
        state->weapon_ref_inited = 1U;
    }

    if (ch1_val > 0) {
        target_angleID7 = ID7_TARGET_ECD_Y;
        CommCan_SetAbsPosition_Degree(0x03,96,90);
    } else if (ch1_val < 0) {
        target_angleID7 = ID7_TARGET_ECD_X;
        CommCan_SetAbsPosition_Degree(0x03,6,90);
    }
}

/*
 * 计算底盘三自由度速度指令。
 * 平移来自 CH_VX/CH_VY；NET 模式旋转来自上位机目标航向 PID；RC 模式旋转由 ch3 直接映射。
 */
static void Chassis_CalcVelocity(RC_InputSource_t input_source, ChassisVelocityCmd *cmd)
{
    float rc_vx;
    float rc_vy;
    float pid_vw_cmd = 0.0f;
    float linear_mag;
    float blend;
    float vw_limit;
    float rc_vw;
    int16_t yaw_target_cdeg;
    int16_t yaw_err_abs_cdeg = 0;
    uint32_t net_age_ms;

    if (cmd == NULL) {
        return;
    }

    rc_vx = (float)RC_Receive_ch(CH_VX) / RC_STICK_FULL_SCALE;
    rc_vy = (float)RC_Receive_ch(CH_VY) / RC_STICK_FULL_SCALE;
    yaw_target_cdeg = g_host_target_yaw_cdeg;
    net_age_ms = NetCtrl_GetAgeMs();

    if (net_age_ms <= NET_CTRL_TIMEOUT_MS) {
        IMU_PID_SetTargetCdeg(yaw_target_cdeg);
        pid_vw_cmd = -IMU_PID_UpdateYaw(NetCtrl_GetYawRaw(), YAW_LOCK_PID_DT_S);

        yaw_err_abs_cdeg = IMU_PID_GetLastErrorCdeg();
        if (yaw_err_abs_cdeg < 0) {
            yaw_err_abs_cdeg = (int16_t)(-yaw_err_abs_cdeg);
        }

        if (yaw_err_abs_cdeg < YAW_LOCK_ERR_DEADBAND_CDEG) {
            pid_vw_cmd = 0.0f;
        } else if (yaw_err_abs_cdeg <= YAW_LOCK_MIN_OUTPUT_ERR_CDEG) {
            if ((pid_vw_cmd > 0.0f) && (pid_vw_cmd < YAW_LOCK_VW_MIN)) {
                pid_vw_cmd = YAW_LOCK_VW_MIN;
            } else if ((pid_vw_cmd < 0.0f) && (pid_vw_cmd > -YAW_LOCK_VW_MIN)) {
                pid_vw_cmd = -YAW_LOCK_VW_MIN;
            }

            if (pid_vw_cmd > YAW_LOCK_VW_NEAR_LIMIT) {
                pid_vw_cmd = YAW_LOCK_VW_NEAR_LIMIT;
            } else if (pid_vw_cmd < -YAW_LOCK_VW_NEAR_LIMIT) {
                pid_vw_cmd = -YAW_LOCK_VW_NEAR_LIMIT;
            }
        } else if (yaw_err_abs_cdeg <= YAW_LOCK_MID_OUTPUT_ERR_CDEG) {
            if ((pid_vw_cmd > 0.0f) && (pid_vw_cmd < YAW_LOCK_VW_MID_MIN)) {
                pid_vw_cmd = YAW_LOCK_VW_MID_MIN;
            } else if ((pid_vw_cmd < 0.0f) && (pid_vw_cmd > -YAW_LOCK_VW_MID_MIN)) {
                pid_vw_cmd = -YAW_LOCK_VW_MID_MIN;
            }

            if (pid_vw_cmd > YAW_LOCK_VW_MID_LIMIT) {
                pid_vw_cmd = YAW_LOCK_VW_MID_LIMIT;
            } else if (pid_vw_cmd < -YAW_LOCK_VW_MID_LIMIT) {
                pid_vw_cmd = -YAW_LOCK_VW_MID_LIMIT;
            }
        }
    } else {
        IMU_PID_SetTargetCdeg(0);
        IMU_PID_Reset();
        pid_vw_cmd = 0.0f;
    }

    cmd->vx = rc_vx * MAX_LINEAR_SPEED;
    cmd->vy = rc_vy * MAX_LINEAR_SPEED;

    linear_mag = sqrtf(rc_vx * rc_vx + rc_vy * rc_vy);
    if (linear_mag > 1.0f) {
        linear_mag = 1.0f;
    }

    if (linear_mag <= YAW_LOCK_MOVE_BLEND_START) {
        blend = 0.0f;
    } else if (linear_mag >= YAW_LOCK_MOVE_BLEND_FULL) {
        blend = 1.0f;
    } else {
        blend = (linear_mag - YAW_LOCK_MOVE_BLEND_START) /
                (YAW_LOCK_MOVE_BLEND_FULL - YAW_LOCK_MOVE_BLEND_START);
    }

    vw_limit = YAW_LOCK_VW_LIMIT_IDLE +
               (YAW_LOCK_VW_LIMIT_MOVE - YAW_LOCK_VW_LIMIT_IDLE) * blend;

    cmd->vw = pid_vw_cmd;
    if (cmd->vw > vw_limit) {
        cmd->vw = vw_limit;
    } else if (cmd->vw < -vw_limit) {
        cmd->vw = -vw_limit;
    }

    if (input_source == RC_INPUT_SOURCE_RC) {
        rc_vw = (float)RC_Receive_ch(CH_VW) / RC_STICK_FULL_SCALE;
        cmd->vw = rc_vw * MAX_LINEAR_SPEED / WHEEL_ROT_RADIUS;
    }
}

/*
 * 应用 AutoControl 对底盘速度的接管。
 * 自动上下楼流程输出 ID5小轮电机速度命令时，将其换算为底盘前后线速度，并清零横移。
 */
static void Chassis_ApplyAutoOverride(ChassisVelocityCmd *cmd)
{
    int16_t auto_chassis_speed = 0;

    if (cmd == NULL) {
        return;
    }

    if (AutoControl_GetChassisSpeedCmd(&auto_chassis_speed) != 0U) {
        cmd->vx = (float)auto_chassis_speed * WHEEL_CIRCUMFERENCE / 360.0f;
        cmd->vy = 0.0f;
    }
}

/*
 * 将底盘 vx/vy/vw 换算为 ID1-ID4 的目标转速。
 * 这里完成麦轮运动学、轮周长换算、电机方向修正和底盘速度限幅。
 */
static void Chassis_CalcMotorTargetSpeed(const ChassisVelocityCmd *cmd, int16_t target_speed[CHASSIS_MOTOR_COUNT])
{
    float wheel_speed[CHASSIS_MOTOR_COUNT];
    uint8_t i;

    if ((cmd == NULL) || (target_speed == NULL)) {
        return;
    }

    wheel_speed[0] = cmd->vx + cmd->vy + cmd->vw * WHEEL_ROT_RADIUS;
    wheel_speed[1] = cmd->vx - cmd->vy + cmd->vw * WHEEL_ROT_RADIUS;
    wheel_speed[2] = cmd->vx - cmd->vy - cmd->vw * WHEEL_ROT_RADIUS;
    wheel_speed[3] = cmd->vx + cmd->vy - cmd->vw * WHEEL_ROT_RADIUS;

    for (i = 0U; i < CHASSIS_MOTOR_COUNT; i++) {
        target_speed[i] = (int16_t)(wheel_speed[i] / WHEEL_CIRCUMFERENCE * 360.0f);
        target_speed[i] *= CHASSIS_MOTOR_DIR[i];

        if (target_speed[i] > CHASSIS_SPEED_LIMIT_DPS) {
            target_speed[i] = CHASSIS_SPEED_LIMIT_DPS;
        } else if (target_speed[i] < -CHASSIS_SPEED_LIMIT_DPS) {
            target_speed[i] = -CHASSIS_SPEED_LIMIT_DPS;
        }
    }
}

/*
 * 更新 ID1-ID4 底盘电机目标。
 * 普通状态写入速度环目标；锁角状态首次记录当前角度，随后用角度环生成速度目标保持四轮不动。
 */
static void Chassis_UpdateMotors(const int16_t target_speed[CHASSIS_MOTOR_COUNT],
                                 uint8_t hold_enable,
                                 MotorControlState *state)
{
    Motor3508_HandleTypeDef *motor;
    PID_HandleTypeDef *angle_pid;
    PID_HandleTypeDef *speed_pid;
    int32_t feedback_angle;
    float speed_target;
    uint8_t i;

    if ((target_speed == NULL) || (state == NULL)) {
        return;
    }

    if (hold_enable != 0U) {
        if (state->chassis_hold_ref_inited == 0U) {
            for (i = 0U; i < CHASSIS_MOTOR_COUNT; i++) {
                motor3508_group.motors[i].target_angle =
                    MotorControl_GetMotorAngleDeg(&motor3508_group.motors[i]);
                MotorControl_ResetPidState(&motor3508_pid.angle_pid[i]);
                MotorControl_ResetPidState(&motor3508_pid.speed_pid[i]);
            }
            state->chassis_hold_ref_inited = 1U;
        }

        for (i = 0U; i < CHASSIS_MOTOR_COUNT; i++) {
            motor = &motor3508_group.motors[i];
            angle_pid = &motor3508_pid.angle_pid[i];
            speed_pid = &motor3508_pid.speed_pid[i];
            feedback_angle = MotorControl_GetMotorAngleDeg(motor);
            speed_target = Motor3508_AnglePID_Calc(angle_pid, motor->target_angle, feedback_angle);

            if (fabsf(angle_pid->error[0]) < 4.0f) {
                motor->target_speed = 0;
                MotorControl_ResetPidState(speed_pid);
            } else {
                motor->target_speed = (int16_t)speed_target;
            }
        }
    } else {
        state->chassis_hold_ref_inited = 0U;

        for (i = 0U; i < CHASSIS_MOTOR_COUNT; i++) {
            motor3508_group.motors[i].target_speed = target_speed[i];
        }
    }
}

/*
 * 更新升降模式下 ID5小轮电机速度目标。
 * 自动动作运行时不覆盖 AutoControl；升降模式下由 ch1 映射速度，其它模式下置零。
 */
static void MotorControl_UpdateID5(void)
{
    int16_t ch1_val;
    int16_t m5_target;

    if (AutoControl_IsMotionRunning() != 0U) {
        return;
    }

    if (MODE == MODE_LIFT_CONTROL) {
        ch1_val = RC_Receive_ch(1);
        m5_target = (int16_t)(ch1_val * ((float)ID5_SPEED_LIMIT_DPS / RC_STICK_FULL_SCALE));

        if (m5_target > ID5_SPEED_LIMIT_DPS) {
            m5_target = ID5_SPEED_LIMIT_DPS;
        } else if (m5_target < -ID5_SPEED_LIMIT_DPS) {
            m5_target = -ID5_SPEED_LIMIT_DPS;
        }

        motor3508_group.motors[4].target_speed = m5_target;
    } else {
        motor3508_group.motors[4].target_speed = 0;
    }
}

/*
 * 将全局目标角写入 ID7武器头夹爪抬升电机及 ID8-ID12 的 3508 句柄。
 * ID6吸盘升降电机目标角由 AutoControl 同步任务维护，因此这里保持原逻辑不写 ID6。
 */
static void MotorControl_UpdateAngleTargets(void)
{
    motor3508_group.motors[6].target_angle = target_angleID7;
    motor3508_group.motors[7].target_angle = target_angleID8;
    motor3508_group.motors[8].target_angle = target_angleID9;
    motor3508_group.motors[9].target_angle = target_angleID10;
    motor3508_group.motors[10].target_angle = target_angleID11;
    motor3508_group.motors[11].target_angle = target_angleID12;
}

/*
 * 执行 3508 级联控制输出。
 * 先清 ID6吸盘升降电机、ID7武器头夹爪抬升电机及 ID8-ID12 的速度目标，再由角度环刷新目标速度，最后统一跑速度环并发送 CAN 指令。
 */
static void MotorControl_Run3508Control(void)
{
    uint8_t i;

    for (i = 5U; i < MOTOR_LOGIC_COUNT; i++) {
        motor3508_group.motors[i].target_speed = 0;
    }

    Motor3508_AngleControl();
    Motor3508_SpeedControl();
}

void MotorControlTaskFunction(void *argument) {
    /*
     * 电机控制主线程（ControlTask）
     * 每个周期执行顺序：
     * 1) 读取输入源并更新模式
     * 2) 执行当前模式动作与执行器控制
     * 3) 计算底盘四轮目标速度或底盘锁角
     * 4) 写入 ID5小轮电机、ID7武器头夹爪抬升电机及 ID8~ID12 的目标
     * 5) 执行 3508 级联控制（角度环->速度环）
     */

    /* 调度周期 */
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    /* 控制状态 */
    MotorControlState state = {0};
    RC_InputSource_t input_source = RC_INPUT_SOURCE_SAFE;
    uint8_t chassis_hold_enable = 0U;

    /* 底盘速度与四轮目标 */
    ChassisVelocityCmd chassis_cmd = {0.0f, 0.0f, 0.0f};
    int16_t chassis_target_speed[CHASSIS_MOTOR_COUNT] = {0};

    (void)argument;
    state.last_input_source = RC_INPUT_SOURCE_SAFE;

    for(;;) {
        input_source = RC_GetInputSource();
        chassis_hold_enable = 0U;

        MotorControl_HandleInputSource(&state, input_source);
        MotorControl_UpdateMode(input_source);
        MotorControl_UpdatePfActuators();
        chassis_hold_enable = MotorControl_RunModeActions(&state);

        Chassis_CalcVelocity(input_source, &chassis_cmd);
        AutoControl_Process();
        Chassis_ApplyAutoOverride(&chassis_cmd);
        Chassis_CalcMotorTargetSpeed(&chassis_cmd, chassis_target_speed);
        Chassis_UpdateMotors(chassis_target_speed, chassis_hold_enable, &state);

        MotorControl_UpdateID5();
        MotorControl_UpdateAngleTargets();
        MotorControl_Run3508Control();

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
    (void)argument;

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
 * 3) 顺序执行 MyAct Stop -> MyAct SetZero -> Damiao Enable -> Damiao SetZero -> MyAct Reset -> A4(0)
 */
void MyActDamiaoZeroTaskFunction(void *argument)
{
    int16_t ch8_last = RC_Receive_ch(8);
    int16_t ch8_now = ch8_last;

    (void)argument;

    for (;;)
    {
        ch8_now = RC_Receive_ch(8);

        if ((ch8_last != 3) && (ch8_now == 3))
        {
            g_myactuator_zeroing_in_progress = 1U;

            // printf("[MYACT] ch8=3，开始将当前位置写为零点\r\n");

            CAN2_Send_MYACTUATOR_StopCmd();
            osDelay(20);

            CAN2_Send_MYACTUATOR_SetCurrentPositionAsZeroCmd();
            osDelay(50);

            CAN2_Send_DAMIAO_EnableCmd(DAMIAO_MOTOR_CAN_ID);
            osDelay(20);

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
        0,                      // ID6吸盘升降电机目标 total_ecd
        0,                      // MYACT target cdeg
        (uint16_t)MYACTUATOR_WEAPON_MAX_SPEED,
        1U,                     // enable DAMIAO
        DAMIAO_MOTOR_CAN_ID,
        DAMIAO_ZERO_TARGET_ANGLE,
        DAMIAO_ZERO_MAX_SPEED
    );
    osThreadExit();
}

void Motor4305ZeroTaskFunction(void *argument)
{
    int16_t ch8_last = RC_Receive_ch(8);
    int16_t ch8_now = ch8_last;

    (void)argument;

    for (;;) {
        ch8_now = RC_Receive_ch(8);

        if (ch8_now == 3) {
            CommCan_SetZeroByCurrentRawAngle(MOTOR4305_CAN_ID);
        }

        ch8_last = ch8_now;
        osDelay(20);
    }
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
    uint8_t motor4305_send_count = 0U;

    (void)argument;

	/////////////////////////
//	 printf("=== 系统启动 CAN 状态 ===\n");
//    Simple_CAN_Check();
  ///////////////////////////
  /* USER CODE BEGIN SystemMonitorTaskFunction */
  for(;;)
  {


	    /* 当前只打印“距离上次接收数据的间隔”，用于调整超时阈值 */
	    {
            // printf("t1:%d,%d,%d,%d,%d,%d,%d,%d\r\n",
            //        (int)motor3508_group.motors[0].target_speed,
            //        (int)motor3508_group.motors[1].target_speed,
            //        (int)motor3508_group.motors[2].target_speed,
            //        (int)motor3508_group.motors[3].target_speed,
            //        (int)motor3508_group.motors[0].speed,
            //        (int)motor3508_group.motors[1].speed,
            //        (int)motor3508_group.motors[2].speed,
            //        (int)motor3508_group.motors[3].speed);
                
                int16_t myact_torque_current = 0;

                // CAN2_Send_MYACTUATOR_ReadMotorStatus2Cmd();
                // if (CAN2_Get_MYACTUATOR_TorqueCurrent(&myact_torque_current) != 0U) {
                //     printf("myact_i:%f\r\n", ((float)myact_torque_current)*0.01*1.9);
                // } else {
                //     printf("myact_i:NA\r\n");
                // }
            uint32_t now_ms = HAL_GetTick();
            uint8_t ir3_online = ((tinyf3_last_update_ms != 0U) &&
                                  ((uint32_t)(now_ms - tinyf3_last_update_ms) <= IR_SENSOR_OFFLINE_TIMEOUT_MS)) ? 1U : 0U;
            uint8_t ir6_online = ((tinyf6_last_update_ms != 0U) &&
                                  ((uint32_t)(now_ms - tinyf6_last_update_ms) <= IR_SENSOR_OFFLINE_TIMEOUT_MS)) ? 1U : 0U;
            int16_t ir3_mm = (ir3_online != 0U) ? (int16_t)tinyf3_distance : -1;
            int16_t ir6_mm = (ir6_online != 0U) ? (int16_t)tinyf6_distance : -1;
            const char *net_state = ((W5500_Present != 0U) && (S0_State == (S_INIT | S_CONN))) ?
                                    "\xE5""\xB7""\xB2""\xE8""\xBF""\x9E""\xE6""\x8E""\xA5" :
                                    "\xE6""\x9C""\xAA""\xE8""\xBF""\x9E""\xE6""\x8E""\xA5";

            printf("ir:%d,%d ch:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d net:%s\r\n",
                   (int)ir3_mm, (int)ir6_mm,
                   (int)RC_Receive_ch(0), (int)RC_Receive_ch(1),
                   (int)RC_Receive_ch(2), (int)RC_Receive_ch(3),
                   (int)RC_Receive_ch(4), (int)RC_Receive_ch(5),
                   (int)RC_Receive_ch(6), (int)RC_Receive_ch(7),
                   (int)RC_Receive_ch(8), (int)RC_Receive_ch(9),
                   net_state);

        }
        //   {
        //       int32_t myact_angle_cdeg = 0;
        //       uint8_t myact_angle_valid;

        //       CAN2_Send_MYACTUATOR_ReadMultiTurnAngleCmd();
        //       myact_angle_valid = CAN2_Get_MYACTUATOR_MultiTurnAngle(&myact_angle_cdeg);

        //       if (myact_angle_valid != 0U) {
        //           printf("ID6吸盘升降电机 total_ecd new:%ld | MYACT angle:%ld(0.01deg)\r\n",
        //                  (long)motor3508_group.motors[5].total_ecd,
        //                  (long)myact_angle_cdeg);
        //       } else {
        //           printf("ID6吸盘升降电机 total_ecd:%ld | MYACT angle:NA\r\n",
        //                  (long)motor3508_group.motors[5].total_ecd);
        //       }
        //   }

	    osDelay(MONITOR_TASK_PERIOD_MS);
  }
  /* USER CODE END SystemMonitorTaskFunction */
}
