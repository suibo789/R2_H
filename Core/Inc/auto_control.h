#ifndef __AUTO_CONTROL_H__
#define __AUTO_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define DAMIAO_ZERO_TARGET_ANGLE       -1.02f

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

/* 新任务：同步将 ID6吸盘升降电机、脉塔与达妙电机移动到指定目标
 * id6_target_ecd: 3508 ID6吸盘升降电机的目标总 ECD
 * myact_target_cdeg: 脉塔目标多圈角度（0.01°）
 * myact_max_speed: 脉塔最大速度限制（设备单位）
 * damiao_enable: 达妙控制使能（0=不控制，1=控制）
 * damiao_can_id: 达妙 CAN ID
 * damiao_target_pos: 达妙目标位置
 * damiao_max_speed: 达妙最大速度
 */
void AutoControl_RunID6AndMyActToTarget(int32_t id6_target_ecd,
                                        int32_t myact_target_cdeg,
                                        uint16_t myact_max_speed,
                                        uint8_t damiao_enable,
                                        uint16_t damiao_can_id,
                                        float damiao_target_pos,
                                        float damiao_max_speed);
/* 夹取高处方块姿态 */
void AutoControl_RunHighCubeGrabPose(void);
void AutoControl_RunLowCubeGrabPose(void);//夹取低处方块姿态			
void AutoControl_RunPutCubeGrabPose(void);//放置到存储结构的姿态
void AutoControl_RunTranCubeGrabPose(void);//吸取与放置到存储结构之间的过渡姿态	
void AutoControl_RuninitialCubeGrabPose(void);//初始姿态
void AutoControl_RunPUTmidCubeGrabPose(void); //放中间方块姿态									
uint8_t AutoControl_IsID6AndMyActTaskRunning(void);
void AutoControl_AbortAll(void);

#ifdef __cplusplus
}
#endif

#endif /* __AUTO_CONTROL_H__ */
