#ifndef __AUTO_CONTROL_H__
#define __AUTO_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"



/*
 * 边沿检测输出定义：
 * 0 = 不变
 * 1 = 上升沿（1 -> 3）
 * 2 = 下降沿（3 -> 1）
 */
typedef enum
{
    AUTO_EDGE_NO_CHANGE = 0,
    AUTO_EDGE_RISING = 1,
    AUTO_EDGE_FALLING = 2
} AutoControl_EdgeState_t;

/*
 * 单通道边沿检测封装：
 * 输入：
 *   ch_id  = 4 或 7（仅支持这两个通道）
 *   ch_now = 当前通道值
 * 输出：
 *   0 = 不变，1 = 上升沿，2 = 下降沿
 */
uint8_t AutoControl_ChannelEdgeDetect_Update(uint8_t ch_id, int16_t ch_now);
void AutoControl_ChannelEdgeDetect_Reset(uint8_t ch_id);

/* 自动下楼流程 */
void AutoControl_RunDownstairs(void);

/* 自动抬升流程 */
void AutoControl_RunLiftUntilHeightDrop(void);

/* 自动流程非阻塞推进（在控制任务周期调用） */
void AutoControl_Process(void);
uint8_t AutoControl_GetChassisSpeedCmd(int16_t *speed_cmd);
uint8_t AutoControl_IsMotionRunning(void);
void AutoControl_ResetSuctionRotateByCh9(void);
void AutoControl_UpdateSuctionRotateByCh9(int16_t ch9_val, uint8_t enable);

/*
 * 三路达妙单次目标接口：
 * damiao03_* 对应 CAN ID 0x03，替代原 3508 ID6 机构；
 * damiao02_* 对应 CAN ID 0x02，替代原脉塔机构；
 * damiao01_* 固定对应 CAN ID 0x01，damiao01_enable 为 1 时本次发送 0x01 指令，为 0 时跳过；
 * 所有位置参数直接使用 rad，所有速度参数直接使用 rad/s。
 * 达妙收到目标后会自行保持位置环，本接口不做后台重复发送和到位判断。
 */
void AutoControl_RunDamiaoSyncToTarget(float damiao03_target_pos,
                                       float damiao03_max_speed,
                                       float damiao02_target_pos,
                                       float damiao02_max_speed,
                                       uint8_t damiao01_enable,
                                       float damiao01_target_pos,
                                       float damiao01_max_speed);

/* 方块模式预置姿态接口；吸盘旋转 0x01 已改由 ch9 单独控制。 */

/* 夹取高处方块姿态 */
void AutoControl_RunHighCubeGrabPose(void);
/* 夹取低处方块姿态 */
void AutoControl_RunLowCubeGrabPose(void);
/* 侧吸姿态 */
void AutoControl_RunPutCubeGrabPose(void);
/* 吸取与放置之间的过渡姿态 */
void AutoControl_RunTranCubeGrabPose(void);
/* 初始姿态 */
void AutoControl_RuninitialCubeGrabPose(void);
/* 放中间方块姿态 */
void AutoControl_RunPUTmidCubeGrabPose(void);
/* 终止自动上下楼流程，并关闭相关气动输出和速度指令 */

void AutoControl_RunPUThighCubeGrabPose(void);//放高处方块姿态
void AutoControl_RunPUThighReserveCubeGrabPose(void);//ch6=7 特殊放置姿态

void AutoControl_AbortAll(void);

#ifdef __cplusplus
}
#endif

#endif /* __AUTO_CONTROL_H__ */
