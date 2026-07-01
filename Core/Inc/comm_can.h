#ifndef __COMM_CAN_H
#define __COMM_CAN_H

#include "main.h"

typedef struct
{
    CAN_RxHeaderTypeDef RxHead;
    uint8_t canRxBuf[8];
} CanRxMessage_t;

typedef struct
{
    uint16_t BootAppStatus;
    uint16_t ApplicationStatus;
    uint16_t HardwardStatus;
    uint8_t CAN_SelfStatues;
} CAN_GetVerInfo_t;

typedef struct
{
    uint16_t BusVoltage_multi100;
    uint16_t BusCurrent_multi100;
    uint8_t Temperature;
    uint8_t RunMode;
    uint8_t SysFault;
} CAN_GetStatusInfo_t;

typedef struct
{
    uint8_t motor_pole;
    float moment_constant;
    uint8_t reduction_ratio;
} CAN_GetMotorPara_t;

typedef struct
{
    uint16_t SingleAbsPosCtrlTragetVal;
    int32_t MultiAbsPosCtrlTragetVal;
} CAN_GetPosition_t;

typedef struct
{
    uint16_t pos_max_get;
    uint16_t vel_max_get;
    uint16_t t_max_get;
} CAN_GetConfigMitCtrlModePara_t;

typedef struct
{
    float curr_Pos;
    float curr_vel;
    float curr_torque;
    uint8_t status;
} CAN_GetCurrentValue_t;

typedef struct
{
    uint8_t Temperature;
    int16_t IqCurrentValue;
    int16_t RealtimeVelocity;
    uint16_t SingleAbsPosCtrlTragetVal;
} CAN_GetRunStatus_t;

typedef struct
{
    float Pos_kp_param;
    float Pos_ki_param;
    float Vel_kp_param;
    float Vel_ki_param;
    int32_t IqCurrentValue;
    int32_t RealtimeVelocity;
    uint8_t SysFault;
    uint16_t offset_angle;
    uint32_t pos_outlimit;
    uint32_t pos_vel_maxiq;
    uint32_t iqslope;
    uint32_t vel_acc;
    uint8_t break_status;
    CAN_GetStatusInfo_t CAN_GetStatusInfo;
    CAN_GetVerInfo_t CAN_GetVerInfo;
    CAN_GetMotorPara_t CAN_GetMotorPara;
    CAN_GetPosition_t CAN_GetPosition;
    CAN_GetConfigMitCtrlModePara_t eCAN_GetConfigMitCtrlModePara;
    CAN_GetCurrentValue_t eCAN_GetCurrentValue;
    CAN_GetRunStatus_t CAN_GetRunStatus;
} _CAN_Para_t;

enum
{
    eCAN_Restart = 0x00,
    eCAN_GetVerInfo = 0xA0,
    eCAN_GetIq = 0xA1,
    eCAN_GetVelocity = 0xA2,
    eCAN_GetPosition = 0xA3,
    eCAN_GetRunStatus = 0xA4,
    eCAN_GetStatusInfo = 0xAE,
    eCAN_ResetFault = 0xAF,
    eCAN_GetMotorPara = 0xB0,
    eCAN_SetZeroByCurrentRawAngle = 0xB1,
    eCAN_SetPosCtrlMaxVelocity = 0xB2,
    eCAN_SetPosVelCtrlMaxIq = 0xB3,
    eCAN_SetIqCtrlSlope = 0xB4,
    eCAN_SetVelCtrlAcc = 0xB5,
    eCAN_Pos_Kp = 0xB6,
    eCAN_Pos_Ki = 0xB7,
    eCAN_Vel_Kp = 0xB8,
    eCAN_Vel_Ki = 0xB9,
    eCAN_SetIqCtrlTragetVal = 0xC0,
    eCAN_SetVelCtrlTragetVal = 0xC1,
    eCAN_SetAbsPosCtrlTragetVal = 0xC2,
    eCAN_SetRelateiveTragetVal = 0xC3,
    eCAN_ShortestHomePosition = 0xC4,
    eCAN_BreakCtrl = 0xCE,
    eCAN_DisableCtrl = 0xCF,
    eCAN_GetConfigMitCtrlModePara = 0xF0,
    eCAN_GetMitCtrlModeRealTimeData = 0xF1,
};

extern _CAN_Para_t MOTOR4305_CANBACK_DATA;
extern CanRxMessage_t CanRxMessage;

void CommCan_Init(void);
void CommCan_SetRxDeviceId(uint16_t dev_addr);
void CommCan_ParseRxFrame(CAN_HandleTypeDef *canHandle,
                          const CAN_RxHeaderTypeDef *rxHeader,
                          const uint8_t rxData[8]);

void CommCan_SysMotorRestart(uint16_t dev_addr);
void CommCan_GetVerInfo(uint16_t dev_addr);
void CommCan_GetIq(uint16_t dev_addr);
void CommCan_GetVelocity(uint16_t dev_addr);
void CommCan_GetPosition(uint16_t dev_addr);
void CommCan_GetStatusInfo(uint16_t dev_addr);
void CommCan_GetMotorPara(uint16_t dev_addr);
void CommCan_CAN_GetRunStatus(uint16_t dev_addr);
void CommCan_SysMotorResetFault(uint16_t dev_addr);

/*
 * 设置电机当前位置为零点。
 *
 * dev_addr:
 *   CAN 标准帧设备 ID，范围 0x000~0x7FF；当前 4305 ID 由上层传入。
 *
 * 功能:
 *   发送 0xB1 命令，让 4305 将“当前机械位置”记录为后续绝对位置控制的 0 度位置。
 *   该函数本身不会下发速度/位置/力矩控制目标，不会主动让电机转动。
 *
 * 注意:
 *   该命令依赖电机固件对零点写入的处理；如需确认成功，可结合回包解析
 *   MOTOR4305_CANBACK_DATA.offset_angle 或实际位置控制效果检查。
 */
void CommCan_SetZeroByCurrentRawAngle(uint16_t dev_addr);

void CommCan_SetPosCtrlMaxVelocity(uint16_t dev_addr, float target_param);
void CommCan_SetPosVelCtrlMaxIq(uint16_t dev_addr, float target_param);
void CommCan_SetIqCtrlSlope(uint16_t dev_addr, float target_param);
void CommCan_SetVelCtrlAcc(uint16_t dev_addr, float target_param);
void CommCan_SetPosKpParam(uint16_t dev_addr, float target_param);
void CommCan_SetPosKiParam(uint16_t dev_addr, float target_param);
void CommCan_SetVelKpParam(uint16_t dev_addr, float target_param);
void CommCan_SetVelKiParam(uint16_t dev_addr, float target_param);
void CommCan_SetIq(uint16_t dev_addr, float target_Iq);
void CommCan_SetVelocity(uint16_t dev_addr, float target_vel);
void CommCan_SetAbsPosition_Count(uint16_t dev_addr, int32_t target_pos);
int32_t CommCan_DegreeToPositionCount(float target_deg);
float CommCan_PositionCountToDegree(int32_t target_count);
uint32_t CommCan_GetPositionRxCount(void);
uint8_t CommCan_GetCachedPosition_Degree(float *position_deg);

/*
 * 按“角度 + 最大速度”执行 4305 相对位置控制。
 *
 * dev_addr:
 *   CAN 标准帧设备 ID，范围 0x000~0x7FF；当前 4305 ID 由上层传入。
 *
 * target_deg:
 *   相对当前位置的目标角度增量，单位为度，可正可负。
 *   0 度表示保持当前位置；-90 度表示相对当前位置反向旋转 90 度。
 *   换算关系为 1 圈 = 360 度 = 16384 Counts。
 *   本函数内部会四舍五入为 int32_t Count，因此理论输入范围约为
 *   -47185920.0 度 ~ +47185920.0 度；实际可用范围还受机械限位、
 *   电机固件多圈范围和安全需求限制。
 *
 * max_speed_rpm:
 *   位置模式最大速度，单位 rpm。建议传非负值；若传负值，本函数会取绝对值。
 *   方向不由速度正负决定，只由 target_deg 的正负决定。
 *
 * 功能:
 *   先调用 CommCan_SetPosCtrlMaxVelocity() 设置位置模式最大速度，
 *   再通过 0xC3 命令下发相对位置目标，CAN 帧 DLC=5，
 *   [0] 为命令码 0xC3，[1]-[4] 为 int32_t Count。
 */
void CommCan_SetAbsPosition_Degree(uint16_t dev_addr, float target_deg, float max_speed_rpm);
void CommCan_SetAbsPositionTarget_Degree(uint16_t dev_addr, float target_deg, float max_speed_rpm);

void CommCan_SetRelateive_Count(uint16_t dev_addr, int32_t target_pos);
void CommCan_ShortestHomePosition(uint16_t dev_addr);
void CommCan_BreakCtrl(uint16_t dev_addr, uint8_t open_or_close);
void CommCan_MotorDisableCtrl(uint16_t dev_addr);
void CommCan_GetMitCtrlModePara(uint16_t dev_addr);
void CommCan_ConfigMitCtrlModePara(uint16_t dev_addr,
                                   float config_pos_max,
                                   float config_vel_max,
                                   float config_t_max);
void CommCan_GetMitCtrlModeRealTimeData(uint16_t dev_addr);
void CommCan_MotorRunCtrlMode_Control(uint32_t dev_addr,
                                      float pos_target,
                                      float vel_target,
                                      float pos_gain_kp,
                                      float vel_gain_kd,
                                      float torque_target);

#endif
