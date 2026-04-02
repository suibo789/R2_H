#include "auto_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_3508.h"
#include "usart.h"

/*
 * Auto lift sequence parameters (adjust for your machine).
 */
#define AUTO_HEIGHT_START_MM        250U   /* Arm drop detection after height >= this value */
#define AUTO_HEIGHT_END_MM          75U    /* Stop condition when height <= this value */
#define AUTO_ID5_HALF_NEG_SPEED     (-2500) /* ID5 negative half speed */
#define AUTO_POLL_DELAY_MS          10U     /* Height polling period */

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
 * @brief Auto lift action:
 *        1) Set lift cylinder to 1 (PF1)
 *        2) Run ID5 at negative half speed
 *        3) Wait until tinyf_distance drops from start threshold to end threshold
 *        4) Set lift cylinder to 0 and stop ID5
 */
void AutoControl_RunLiftUntilHeightDrop(void)
{
    uint8_t started_drop_detect = 0U;

    /* 1) Enable lift cylinder */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_SET);

    /* 2) ID5 negative half speed */
    motor3508_group.motors[4].target_speed = AUTO_ID5_HALF_NEG_SPEED;

    /* 3) Wait for height drop from start to end threshold */
    while (1)
    {
        uint16_t height_mm = tinyf_distance;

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

        /* Keep motor control output running while waiting in this routine. */
        Motor3508_AngleControl();
        Motor3508_SpeedControl();
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_DELAY_MS));
    }

    /* 4) Reset lift cylinder */
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);

    /* Safety: stop ID5 after finishing */
    motor3508_group.motors[4].target_speed = 0;
    Motor3508_SpeedControl();
}
