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

/* 自动下楼流程 */
void AutoControl_RunDownstairs(void);

/* 自动抬升流程 */
void AutoControl_RunLiftUntilHeightDrop(void);

/* 自动流程非阻塞推进（在控制任务周期调用） */
void AutoControl_Process(void);

#ifdef __cplusplus
}
#endif

#endif /* __AUTO_CONTROL_H__ */
