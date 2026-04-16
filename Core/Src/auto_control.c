#include "auto_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_3508.h"
#include "usart.h"

/*
 * 自动控制参数（可按实机调整）
 */
#define AUTO_HEIGHT_START_MM        250U     /* 高度上阈值（mm） */
#define AUTO_HEIGHT_END_MM          75U      /* 高度下阈值（mm） */
#define AUTO_ID5_HALF_NEG_SPEED     (-2500)  /* ID5 负向半速 */
#define AUTO_POLL_DELAY_MS          10U      /* 轮询周期（ms） */
#define AUTO_CYLINDER_SETTLE_MS     6000U     /* PF1 置位后的建立时间（ms） */

/*
 * 内部单通道边沿检测：
 * 1 -> 3 记为上升沿(1)
 * 3 -> 1 记为下降沿(2)
 * 其他情况记为不变(0)
 */
static uint8_t AutoControl_SingleEdgeDetect(int16_t last, int16_t now)
{
    if ((last == 1) && (now == 3))
    {
        return (uint8_t)AUTO_EDGE_RISING;
    }
    if ((last == 3) && (now == 1))
    {
        return (uint8_t)AUTO_EDGE_FALLING;
    }
    return (uint8_t)AUTO_EDGE_NO_CHANGE;
}

/*
 * 单通道边沿检测封装：
 * ch_id 传 4 或 7，分别检测对应通道边沿。
 * 内部会为 ch4/ch7 各自保存上一次值，互不干扰。
 */
uint8_t AutoControl_ChannelEdgeDetect_Update(uint8_t ch_id, int16_t ch_now)
{
    static int16_t ch4_last = 0;
    static int16_t ch7_last = 0;
    uint8_t edge = (uint8_t)AUTO_EDGE_NO_CHANGE;

    if (ch_id == 4U)
    {
        edge = AutoControl_SingleEdgeDetect(ch4_last, ch_now);
        ch4_last = ch_now;
    }
    else if (ch_id == 7U)
    {
        edge = AutoControl_SingleEdgeDetect(ch7_last, ch_now);
        ch7_last = ch_now;
    }

    return edge;
}

/*
 * @brief 自动抬升动作：
 *        1) 将升降气缸置 1（PF1）
 *        2) 让 ID5 以负向半速运行
 *        3) 等待 tinyf6_distance 从起始阈值下降到结束阈值
 *        4) 将升降气缸置 0，并停止 ID5
 */
void AutoControl_RunLiftUntilHeightDrop(void)
{
    uint8_t started_drop_detect = 0U;

    /* 1) 打开升降气缸 */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
    motor3508_group.motors[4].target_speed = 0;

    /* 给气缸预留建立时间：让出 CPU，不阻塞 RTOS 调度 */
#if (AUTO_CYLINDER_SETTLE_MS > 0U)
    vTaskDelay(pdMS_TO_TICKS(AUTO_CYLINDER_SETTLE_MS));
#endif

    /* 2) ID5 负向半速运行 */
    motor3508_group.motors[4].target_speed = AUTO_ID5_HALF_NEG_SPEED;

    /* 3) 等待高度从起始阈值下降到结束阈值 */
    while (1)
    {
        uint16_t height_mm = tinyf6_distance;

        if (started_drop_detect == 0U)
        {
            if (height_mm >= AUTO_HEIGHT_START_MM)
            {
                started_drop_detect = 1U;
            }
        }
        else
        {
            if (height_mm <= AUTO_HEIGHT_END_MM)
            {
                break;
            }
        }

        /* 在等待过程中持续执行电机控制输出 */
        Motor3508_AngleControl();
        Motor3508_SpeedControl();
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_DELAY_MS));
    }

    /* 4) 关闭升降气缸 */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);

    /* 安全处理：结束后停止 ID5 */
    motor3508_group.motors[4].target_speed = 0;
    Motor3508_SpeedControl();
}

/*
 * @brief 自动下楼动作：
 *        1) 等待红外高度小于 75mm
 *        2) 麦轮底盘给 1/10 满值负值倒退（ID1~ID4）
 *        3) 检测到红外测距大于 250mm 后，打开气缸，ID5 半速正转
 *        4) 满足某个条件后，关闭气缸并停止小轮与底盘
 */
void AutoControl_RunDownstairs(void)
{
    const int16_t chassis_back_speed = -500; /* 5000 的 1/10 负值 */
    const int16_t id5_half_pos_speed = 2500; /* ID5 正向半速 */

    /* 1) 等待红外高度 < 75mm */
    while (tinyf6_distance >= AUTO_HEIGHT_END_MM)
    {
        Motor3508_AngleControl();
        Motor3508_SpeedControl();
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_DELAY_MS));
    }

    /* 2) 底盘倒退 */
    for (int i = 0; i < 4; i++)
    {
        motor3508_group.motors[i].target_speed = chassis_back_speed;
    }

    while (tinyf6_distance <= AUTO_HEIGHT_START_MM)
    {
        Motor3508_AngleControl();
        Motor3508_SpeedControl();
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_DELAY_MS));
    }

    /* 3) 打开气缸 + ID5 正向半速 */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);
    motor3508_group.motors[4].target_speed = id5_half_pos_speed;

    while (1)
    {
        /* TODO：3号红外传感器检测到高度大于250时执行*/
        uint8_t stop_condition_met = (tinyf3_distance > 250U) ? 1U : 0U;
        if (stop_condition_met != 0U)
        {
            break;
        }

        Motor3508_AngleControl();
        Motor3508_SpeedControl();
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_DELAY_MS));
    }

    /* 4) 关闭气缸并停止小轮/底盘 */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
    motor3508_group.motors[4].target_speed = 0;
    for (int i = 0; i < 4; i++)
    {
        motor3508_group.motors[i].target_speed = 0;
    }
    Motor3508_SpeedControl();
}
