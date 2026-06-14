#ifndef __MOTOR_3508_H
#define __MOTOR_3508_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "can.h"
// 3508电机硬件参数
#define ENCODER_MAX       8192    // 编码器分辨率（一圈脉冲数）
// C620/C610 CAN电流指令范围：-16384 ~ 16384
#define MOTOR_CAN_CMD_MAX 16384
#define MOTOR_CAN_CMD_MIN -16384
#define CAN_CTRL_ID_M1M4    0x200   // 控制物理ID 1-4号电机
#define CAN_CTRL_ID_M5M8    0x1FF   // 控制物理ID 5-8号电机

// 电机反馈ID基地址
#define CAN_3508_FEEDBACK_BASE 0x201  // 电机反馈ID基地址

// 1. 定义12个逻辑电机ID
typedef enum {
    MOTOR_LOGIC_1 = 0,  // CAN1, 物理ID=1
    MOTOR_LOGIC_2,      // CAN1, 物理ID=2
    MOTOR_LOGIC_3,      // CAN1, 物理ID=3
    MOTOR_LOGIC_4,      // CAN1, 物理ID=4
    MOTOR_LOGIC_5,      // CAN1, 物理ID=5，ID5小轮电机
    MOTOR_LOGIC_6,      // CAN1, 物理ID=6，ID6吸盘升降电机
    MOTOR_LOGIC_7,      // CAN2, 物理ID=1，逻辑ID7武器头夹爪抬升电机  <-- 映射
    MOTOR_LOGIC_8,      // CAN2, 物理ID=2  <-- 映射
    MOTOR_LOGIC_9,      // CAN2, 物理ID=3  <-- 映射
    MOTOR_LOGIC_10,     // CAN2, 物理ID=4  <-- 映射
    MOTOR_LOGIC_11,     // CAN2, 物理ID=5  <-- 映射
    MOTOR_LOGIC_12,     // CAN2, 物理ID=6  <-- 映射
    MOTOR_LOGIC_COUNT   // 电机总数
} Motor_Logic_ID;

// 2. 定义每个逻辑电机对应的CAN总线和物理ID
typedef struct {
    CAN_HandleTypeDef* can_handle;
    uint8_t physical_id;
} Motor_ID_Mapping;

// 这个数组是软件层面的核心映射表
static const Motor_ID_Mapping motor_id_map[MOTOR_LOGIC_COUNT] = {
    // CAN1 电机
    {&hcan1, 1},  // MOTOR_LOGIC_1
    {&hcan1, 2},  // MOTOR_LOGIC_2
    {&hcan1, 3},  // MOTOR_LOGIC_3
    {&hcan1, 4},  // MOTOR_LOGIC_4
    {&hcan1, 5},  // MOTOR_LOGIC_5，ID5小轮电机
    {&hcan1, 6},  // MOTOR_LOGIC_6，ID6吸盘升降电机
    // CAN2 电机 (物理ID 1-6 映射到逻辑ID 7-12)
    {&hcan2, 1},  // MOTOR_LOGIC_7，ID7武器头夹爪抬升电机
    {&hcan2, 2},  // MOTOR_LOGIC_8
    {&hcan2, 3},  // MOTOR_LOGIC_9
    {&hcan2, 4},  // MOTOR_LOGIC_10
    {&hcan2, 5},  // MOTOR_LOGIC_11
    {&hcan2, 6},  // MOTOR_LOGIC_12
};
// 每个总线的控制ID映射
typedef struct {
    uint16_t ctrl_id1;  // 控制物理ID 1-4 → 固定0x200
    uint16_t ctrl_id2;  // 控制物理ID 5-8 → 固定0x1FF
} CAN_Ctrl_ID_Map;

// CAN1和CAN2的控制ID
static const CAN_Ctrl_ID_Map can_ctrl_id_map[] = {
    {0x200, 0x1FF},  // CAN1控制ID
    {0x200, 0x1FF}   // CAN2控制ID（总线独立，ID可重复）
};

// 电机数量定义
#define CAN1_MOTOR_COUNT 6  // CAN1控制6个电机
#define CAN2_MOTOR_COUNT 6  // CAN2控制6个电机
#define TOTAL_MOTOR_COUNT (CAN1_MOTOR_COUNT + CAN2_MOTOR_COUNT)
// PID控制模式
typedef enum {
    PID_POSITION = 0,  // 位置式PID
    PID_VELOCITY       // 速度式PID（增量式）
} PID_Mode;

// PID参数结构体
typedef struct {
    PID_Mode mode;         // 控制模式
    float kp;              // 比例系数
    float ki;              // 积分系数
    float kd;              // 微分系数
    float max_out;         // 输出最大值（限幅）
    float max_iout;        // 积分项最大值（防饱和）
    float target;          // 目标值
    float feedback;        // 反馈值
    float output;          // 输出值
    float p_out;           // 比例项输出
    float i_out;           // 积分项输出
    float d_out;           // 微分项输出
    float error[3];        // 误差缓存（0:当前,1:上一次,2:上上次）
} PID_HandleTypeDef;

// 单电机状态结构体
typedef struct {
    uint16_t ecd;          // 当前编码器值（0~8191）
    int16_t speed;         // 当前转速（dps）
    int16_t current;       // 当前电流（mA）
    uint8_t temp;          // 温度（℃）
    int32_t total_ecd;     // 总编码器值（累计圈数，处理溢出）
    uint16_t last_ecd;     // 上一次编码器值
    int16_t target_speed;  // 目标转速（dps）
    int32_t target_angle;  // 目标角度（度，角度环用，多圈）
    int16_t can_cmd;       // 当前CAN电流指令（发送给电调）
    uint8_t init_flag;     // 初始化标志（0:未初始化,1:已初始化）
} Motor3508_HandleTypeDef;

// 12电机集合结构体
typedef struct {
    Motor3508_HandleTypeDef motors[MOTOR_LOGIC_COUNT];
} Motor3508_GroupTypeDef;

// 12电机PID参数集合
typedef struct {
    PID_HandleTypeDef speed_pid[MOTOR_LOGIC_COUNT];
    PID_HandleTypeDef angle_pid[MOTOR_LOGIC_COUNT];
} Motor3508_PIDGroupTypeDef;


// 全局变量声明
extern CAN_HandleTypeDef hcan1;                     // CAN句柄
extern CAN_HandleTypeDef hcan2;
extern Motor3508_GroupTypeDef motor3508_group;      // 12电机集合
extern Motor3508_PIDGroupTypeDef motor3508_pid;     // 12电机PID参数集合

// 函数声明
void Motor3508_PID_Init(void);
float Motor3508_SpeedPID_Calc(PID_HandleTypeDef *pid, int16_t target, int16_t feedback);
float Motor3508_AnglePID_Calc(PID_HandleTypeDef *pid, int32_t target, int32_t feedback);
void Motor3508_ParseFeedback(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t *data); // 增加hcan参数
void Motor3508_CalcTotalECD(Motor3508_HandleTypeDef *motor);
void Motor3508_SpeedControl(void);
void Motor3508_AngleControl(void);
// 废弃旧的发送函数，使用新的、基于逻辑ID的函数
// void Motor3508_SendCmd_CAN1(...);
// void Motor3508_SendCmd_CAN2(...);
void Motor3508_Send_All_Cmd(void); // 新的发送函数
void CAN2_Send_MYACTUATOR_AbsolutePosition_ClosedLoop_ControlCmd(int32_t angleControl, uint16_t maxSpeed);//脉塔电机的绝对位置发送函数
void CAN2_Send_MYACTUATOR_SpeedControlCmd(int32_t speedControl);//脉塔电机的速度控制发送函数
void CAN2_Send_MYACTUATOR_ReadMultiTurnAngleCmd(void);           // 读取脉塔多圈绝对角度(0x92)
uint8_t CAN2_Get_MYACTUATOR_MultiTurnAngle(int32_t *angle_cdeg); // 获取最近一次角度值(单位0.01°)
uint8_t CAN2_Get_MYACTUATOR_TorqueCurrent(int16_t *torque_current); // 获取最近一次状态2转矩电流(0x9C)
void CAN2_Send_MYACTUATOR_SetCurrentPositionAsZeroCmd(void);    // 设当前位置为零点
void CAN2_Send_MYACTUATOR_SystemResetCmd(void);                 // 系统复位，使新零点生效
void CAN2_Send_MYACTUATOR_StopCmd(void);                        // 停止指令
void CAN2_Send_MYACTUATOR_BrakeLockCmd(void);                   // 刹车锁定
void CAN2_Send_MYACTUATOR_BrakeReleaseCmd(void);                // 刹车释放

#define DAMIAO_PID_INDEX_CURRENT_KP   0x01U
#define DAMIAO_PID_INDEX_CURRENT_KI   0x02U
#define DAMIAO_PID_INDEX_SPEED_KP     0x04U
#define DAMIAO_PID_INDEX_SPEED_KI     0x05U
#define DAMIAO_PID_INDEX_POSITION_KP  0x07U
#define DAMIAO_PID_INDEX_POSITION_KI  0x08U
#define DAMIAO_PID_INDEX_POSITION_KD  0x09U

void CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(uint16_t can_id, float p_des, float v_des); // 达妙位置速度模式(0x100+ID, float/float)
void CAN2_Send_DAMIAO_SetCurrentPositionAsZeroCmd(uint16_t can_id);                                                       // 达妙设置当前点为零点
void CAN2_Send_DAMIAO_SavePositionZeroToFlashCmd(uint16_t can_id);                                                       // 达妙保存当前位置零点到Flash(FF..FE)
void CAN2_Send_DAMIAO_SetPIDParamCmd(uint16_t can_id, uint8_t param_index, float param_value, uint8_t save_to_rom);     // 达妙写PID参数(0x31/0x32)
void CAN2_Send_DAMIAO_EnableCmd(uint16_t can_id);                                                                         // 达妙使能(FF FF FF FF FF FF FF FC)
uint8_t CAN2_Get_DAMIAO_Torque(uint8_t motor_id, float *torque_nm, uint32_t *update_ms);
uint8_t CAN2_Refresh_DAMIAO_PositionVelocityCmd(uint8_t motor_id);

/*
 * DM-IMU (CAN) 轻量接口：最小改动接入，支持读取航向角等数据
 * 使用顺序：
 * 1) 初始化一次：DMIMU_CAN_Init(imu_can_id, mst_can_id, &hcanX)
 * 2) 周期请求：DMIMU_CAN_RequestEuler/Gyro/Accel/Quat
 * 3) 读取数据：DMIMU_CAN_GetXXX(...)，返回1表示已有有效数据
 * 4) 在线判断：DMIMU_CAN_IsOnline(timeout_ms)
 */
void DMIMU_CAN_Init(uint16_t imu_can_id, uint16_t mst_can_id, CAN_HandleTypeDef *hcan); // 绑定IMU与CAN
void DMIMU_CAN_RequestEuler(void);                                                         // 请求欧拉角
void DMIMU_CAN_RequestGyro(void);                                                          // 请求角速度
void DMIMU_CAN_RequestAccel(void);                                                         // 请求加速度
void DMIMU_CAN_RequestQuat(void);                                                          // 请求四元数
uint8_t DMIMU_CAN_GetEuler(float *pitch, float *yaw, float *roll);                        // 读欧拉角
uint8_t DMIMU_CAN_GetGyro(float *gx, float *gy, float *gz);                               // 读角速度
uint8_t DMIMU_CAN_GetAccel(float *ax, float *ay, float *az);                              // 读加速度
float DMIMU_CAN_GetYaw(void);                                                              // 直接读航向角
uint8_t DMIMU_CAN_IsOnline(uint32_t timeout_ms);                                           // timeout内有回包=在线
void CAN2_Send_MYACTUATOR_ReadMotorStatus2Cmd(void);
#endif
