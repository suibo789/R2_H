#include "auto_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_3508.h"
#include "usart.h"

/*
    达妙电机对应情况：
    升降03
    前后旋转02
    吸盘旋转01
 * 自动控制通用参数。
 * 这些宏只描述自动上下楼自身的时序/阈值。
 */
#define AUTO_HEIGHT_START_MM        250U     /* 高度上阈值(mm)*/
#define AUTO_HEIGHT_END_MM          150U     /* 高度下阈值(mm)*/
#define AUTO_ID5_HALF_NEG_SPEED     (3000)  /* ID5 小轮电机半速，自动抬升流程使用 */
#define AUTO_LIFT_CHASSIS_FORWARD_SPEED 350  /* 上楼时麦轮底盘向前速度 */
#define AUTO_CYLINDER_SETTLE_MS     1150U     /* 上下楼梯气缸(PF0)动作后的稳定等待时间(ms) */
#define AUTO_DOWN_BRAKE_SPEED       250       /* 下楼停止前 ID5 小轮短时反向急停速度 */
#define AUTO_DOWN_BRAKE_MS          120U     /* 反向刹车脉冲持续时间(ms) */

// 三个达妙电机的单次位置控制参数。
// 位置单位统一为 rad，速度单位统一为 rad/s。
#define AUTO_DAMIAO_ENABLE_SETTLE_MS    1U        /* 首次使能后等待 1ms，让 CAN2 邮箱腾出位置再发目标帧 */
#define AUTO_DAMIAO01_CAN_ID            0x01U     /* 吸盘旋转电机 */
#define AUTO_DAMIAO02_CAN_ID            0x02U     /* 机械臂前后旋转电机*/
#define AUTO_DAMIAO03_CAN_ID            0x03U     /* 机械臂升降电机 */
#define AUTO_SUCTION_ROTATE_CH_EXTRA_NEG_TH   (-700)  /* ch9 -800档：比负向姿态继续多转90度 */
#define AUTO_SUCTION_ROTATE_CH_NEG_LOW_TH     (-500)  /* ch9 -200~-500档：负向姿态 */
#define AUTO_SUCTION_ROTATE_CH_NEG_HIGH_TH    (-200)
#define AUTO_SUCTION_ROTATE_CH_CENTER_LOW_TH  200     /* ch9 200~500档：初始姿态 */
#define AUTO_SUCTION_ROTATE_CH_CENTER_HIGH_TH 500
#define AUTO_SUCTION_ROTATE_CH_POS_TH         700     /* ch9 +800档：正向姿态 */
#define AUTO_SUCTION_ROTATE_EXTRA_NEG_POS     (-3.14f)/* 负向姿态再多90度目标位置(rad) */
#define AUTO_SUCTION_ROTATE_NEG_POS           (-1.57f)/* 负向姿态目标位置(rad) */
#define AUTO_SUCTION_ROTATE_CENTER_POS        0.0f    /* 初始姿态目标位置(rad) */
#define AUTO_SUCTION_ROTATE_POS_POS           1.57f   /* 正向姿态目标位置(rad) */
#define AUTO_SUCTION_ROTATE_MAX_SPEED   2.5f    /* 吸盘旋转最大速度(rad/s) */
#define AUTO_SUCTION_ROTATE_POSE_KEEP   100     /* 保持区：不下发新目标 */
#define AUTO_SUCTION_ROTATE_POSE_UNKNOWN 99     /* 未知姿态，用于复位状态 */
#define AUTO_SUCTION_ROTATE_POSE_EXTRA_NEG (-2) /* 负向姿态再多90度标记 */
#define AUTO_SUCTION_ROTATE_POSE_NEG    (-1)    /* 负向姿态标记 */
#define AUTO_SUCTION_ROTATE_POSE_CENTER 0       /* 初始姿态标记 */
#define AUTO_SUCTION_ROTATE_POSE_POS    1       /* 正向姿态标记 */
#define AUTO_DAMIAO02_DEFAULT_MAX_SPEED 3.3f  /* 达妙 0x02 默认最大速度(rad/s)*/
#define AUTO_DAMIAO03_DEFAULT_MAX_SPEED 12.0f /* 达妙 0x03 默认最大速度(rad/s)*/

// 夹取高处方块姿态：三路达妙目标位置与速度。ok
#define AUTO_CUBE_HIGH_DAMIAO03_TARGET_POS   -24.5f
#define AUTO_CUBE_HIGH_DAMIAO03_MAX_SPEED    AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_HIGH_DAMIAO02_TARGET_POS   -6.30f
#define AUTO_CUBE_HIGH_DAMIAO02_MAX_SPEED    AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_HIGH_DAMIAO01_TARGET_POS   0.0f
#define AUTO_CUBE_HIGH_DAMIAO01_MAX_SPEED    2.5f

// 夹取低处方块姿态：三路达妙目标位置与速度。ok
#define AUTO_CUBE_LOW_DAMIAO03_TARGET_POS    0.0f
#define AUTO_CUBE_LOW_DAMIAO03_MAX_SPEED     AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_LOW_DAMIAO02_TARGET_POS    -6.15f
#define AUTO_CUBE_LOW_DAMIAO02_MAX_SPEED     AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_LOW_DAMIAO01_TARGET_POS    0.0f
#define AUTO_CUBE_LOW_DAMIAO01_MAX_SPEED     2.5f

// 侧吸姿态：三路达妙目标位置与速度。
#define AUTO_CUBE_LATERAL_DAMIAO03_TARGET_POS    -20.04f
#define AUTO_CUBE_LATERAL_DAMIAO03_MAX_SPEED     AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_LATERAL_DAMIAO02_TARGET_POS    -6.18f
#define AUTO_CUBE_LATERAL_DAMIAO02_MAX_SPEED     AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_LATERAL_DAMIAO01_TARGET_POS    0.0f
#define AUTO_CUBE_LATERAL_DAMIAO01_MAX_SPEED     2.5f

// 吸取与放置之间的过渡姿态：三路达妙目标位置与速度。ok
#define AUTO_CUBE_TRAN_DAMIAO03_TARGET_POS   -3.14f
#define AUTO_CUBE_TRAN_DAMIAO03_MAX_SPEED    AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_TRAN_DAMIAO02_TARGET_POS   0.0f
#define AUTO_CUBE_TRAN_DAMIAO02_MAX_SPEED    AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_TRAN_DAMIAO01_TARGET_POS   0.0f
#define AUTO_CUBE_TRAN_DAMIAO01_MAX_SPEED    2.25f

// 初始姿态：三路达妙目标位置与速度。ok
#define AUTO_CUBE_ZERO_DAMIAO03_TARGET_POS   0.0f
#define AUTO_CUBE_ZERO_DAMIAO03_MAX_SPEED    AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_ZERO_DAMIAO02_TARGET_POS   0.0f
#define AUTO_CUBE_ZERO_DAMIAO02_MAX_SPEED    AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_ZERO_DAMIAO01_TARGET_POS   0.0f
#define AUTO_CUBE_ZERO_DAMIAO01_MAX_SPEED    3.6f

// 放中间方块姿态：三路达妙目标位置与速度。
#define AUTO_CUBE_PUTMID_DAMIAO03_TARGET_POS -15.5f
#define AUTO_CUBE_PUTMID_DAMIAO03_MAX_SPEED  AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTMID_DAMIAO02_TARGET_POS 0.0f
#define AUTO_CUBE_PUTMID_DAMIAO02_MAX_SPEED  AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTMID_DAMIAO01_TARGET_POS 0.0f
#define AUTO_CUBE_PUTMID_DAMIAO01_MAX_SPEED  3.6f
// 放高处方块姿态：三路达妙目标位置与速度。
#define AUTO_CUBE_PUTHIGH_DAMIAO03_TARGET_POS -18.5f
#define AUTO_CUBE_PUTHIGH_DAMIAO03_MAX_SPEED  AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTHIGH_DAMIAO02_TARGET_POS 0.0f
#define AUTO_CUBE_PUTHIGH_DAMIAO02_MAX_SPEED  AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTHIGH_DAMIAO01_TARGET_POS 0.0f
#define AUTO_CUBE_PUTHIGH_DAMIAO01_MAX_SPEED  3.6f
// 放置特殊方块姿态：三路达妙目标位置与速度。
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO03_TARGET_POS 3.0f
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO03_MAX_SPEED  AUTO_DAMIAO03_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO02_TARGET_POS -6.15f
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO02_MAX_SPEED  AUTO_DAMIAO02_DEFAULT_MAX_SPEED
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO01_TARGET_POS 0.0f
#define AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO01_MAX_SPEED  2.5f  
typedef enum
{
    AUTO_LIFT_IDLE = 0,
    AUTO_LIFT_WAIT_SETTLE,
    AUTO_LIFT_WAIT_DROP
} AutoLiftState_t;

typedef enum
{
    AUTO_DOWN_IDLE = 0,
    AUTO_DOWN_WAIT_LOW,
    AUTO_DOWN_BACKING,
    AUTO_DOWN_WAIT_CYL_SETTLE,
    AUTO_DOWN_WAIT_STOP,
    AUTO_DOWN_BRAKE_PULSE
} AutoDownState_t;

static AutoLiftState_t s_lift_state = AUTO_LIFT_IDLE;
static AutoDownState_t s_down_state = AUTO_DOWN_IDLE;
static uint32_t s_lift_state_tick = 0U;
static uint32_t s_down_state_tick = 0U;
static uint8_t s_lift_started_drop_detect = 0U;
static uint8_t s_chassis_speed_cmd_active = 0U;
static int16_t s_chassis_speed_cmd = 0;
static int16_t s_ch4_last = 0;
static int16_t s_ch7_last = 0;
static uint8_t s_damiao01_enabled = 0U;
static uint8_t s_damiao02_enabled = 0U;
static uint8_t s_damiao03_enabled = 0U;
static int8_t s_suction_rotate_pose = AUTO_SUCTION_ROTATE_POSE_UNKNOWN;

static uint8_t AutoControl_EnableDamiaoOnce(uint16_t can_id, uint8_t *enabled_flag)
{
    if ((enabled_flag != NULL) && (*enabled_flag == 0U))
    {
        CAN2_Send_DAMIAO_EnableCmd(can_id);
        *enabled_flag = 1U;
        return 1U;
    }

    return 0U;
}

// 立即单次下发三路达妙目标。
// 达妙进入位置环后会自行保持目标位置，这里不做重复发送或到位判断。
static void AutoControl_SendDamiaoTargetsOnce(float damiao03_target_pos,
                                              float damiao03_max_speed,
                                              float damiao02_target_pos,
                                              float damiao02_max_speed,
                                              uint8_t damiao01_enable,
                                              float damiao01_target_pos,
                                              float damiao01_max_speed)
{
    uint8_t enable_sent = 0U;

    enable_sent |= AutoControl_EnableDamiaoOnce(AUTO_DAMIAO03_CAN_ID, &s_damiao03_enabled);
    enable_sent |= AutoControl_EnableDamiaoOnce(AUTO_DAMIAO02_CAN_ID, &s_damiao02_enabled);
    if (damiao01_enable != 0U)
    {
        enable_sent |= AutoControl_EnableDamiaoOnce(AUTO_DAMIAO01_CAN_ID, &s_damiao01_enabled);
    }

    if (enable_sent != 0U)
    {
        vTaskDelay(pdMS_TO_TICKS(AUTO_DAMIAO_ENABLE_SETTLE_MS));
    }

    CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
        AUTO_DAMIAO03_CAN_ID,
        damiao03_target_pos,
        damiao03_max_speed
    );

    CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
        AUTO_DAMIAO02_CAN_ID,
        damiao02_target_pos,
        damiao02_max_speed
    );

    if (damiao01_enable != 0U)
    {
        CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
            AUTO_DAMIAO01_CAN_ID,
            damiao01_target_pos,
            damiao01_max_speed
        );
    }
}

static void AutoControl_SetChassisSpeedCmd(int16_t speed_cmd)
{
    s_chassis_speed_cmd = speed_cmd;
    s_chassis_speed_cmd_active = 1U;
}

uint8_t AutoControl_GetChassisSpeedCmd(int16_t *speed_cmd)
{
    if (speed_cmd != NULL)
    {
        *speed_cmd = s_chassis_speed_cmd;
    }
    return s_chassis_speed_cmd_active;
}

/*
 * 内部单通道边沿检测：
 * 1 -> 3 记为上升沿；
 * 3 -> 1 记为下降沿；
 * 其它变化都视为无有效边沿。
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
 * ch_id 传 4 或 7，分别检测对应遥控通道的档位边沿。
 * 内部会为 ch4/ch7 各自保存上一次值，互不干扰。
 */
uint8_t AutoControl_ChannelEdgeDetect_Update(uint8_t ch_id, int16_t ch_now)
{
    uint8_t edge = (uint8_t)AUTO_EDGE_NO_CHANGE;

    if (ch_id == 4U)
    {
        edge = AutoControl_SingleEdgeDetect(s_ch4_last, ch_now);
        s_ch4_last = ch_now;
    }
    else if (ch_id == 7U)
    {
        edge = AutoControl_SingleEdgeDetect(s_ch7_last, ch_now);
        s_ch7_last = ch_now;
    }

    return edge;
}

void AutoControl_ChannelEdgeDetect_Reset(uint8_t ch_id)
{
    if ((ch_id == 4U) || (ch_id == 0U))
    {
        s_ch4_last = 0;
    }
    if ((ch_id == 7U) || (ch_id == 0U))
    {
        s_ch7_last = 0;
    }
}

/*
 * 自动抬升动作：
 * 1) 将上下楼梯气缸 PF0 置位；
 * 2) 等待气缸稳定后，让 ID5 小轮电机负向半速运行；
 * 3) 等待 tinyf6_distance 从高位区域下降到结束阈值；
 * 4) 到位后关闭 PF0，并停止 ID5 小轮电机。
 */
void AutoControl_RunLiftUntilHeightDrop(void)
{
    /* 触发后由 AutoControl_Process 周期推进，调用处不会被阻塞。 */
    if ((s_lift_state != AUTO_LIFT_IDLE) || (s_down_state != AUTO_DOWN_IDLE))
    {
        return;
    }

    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
    motor3508_group.motors[4].target_speed = 0;
    s_lift_started_drop_detect = 0U;
    s_lift_state_tick = HAL_GetTick();
    s_lift_state = AUTO_LIFT_WAIT_SETTLE;
}

/*
 * 自动下楼动作：
 * 1) 等待红外高度进入低位区域；
 * 2) 让麦轮底盘低速倒退；
 * 3) 检测到测距进入高位区域后，打开上下楼梯气缸 PF0，并让 ID5 小轮正向半速运行；
 * 4) 满足停止条件后关闭 PF0，停止 ID5 小轮和底盘，再给一个短时反向刹车。
 */
void AutoControl_RunDownstairs(void)
{
    if ((s_down_state != AUTO_DOWN_IDLE) || (s_lift_state != AUTO_LIFT_IDLE))
    {
        return;
    }
    motor3508_group.motors[4].target_speed = 0;
    s_down_state = AUTO_DOWN_WAIT_LOW;
}

/*
 * 对外通用接口：直接给三路达妙指定目标。
 * damiao03_* 对应 CAN ID 0x03，替代原 3508 ID6 的机构；
 * damiao02_* 对应 CAN ID 0x02，替代原脉塔机构；
 * damiao01_* 对应原有 CAN ID 0x01 达妙，damiao01_enable 为 0 时不下发 0x01。
 * 所有目标位置直接传入 rad，所有最大速度直接传入 rad/s。
 * 达妙驱动器收到目标后会自行保持位置环，因此本接口只负责立刻发送一次目标帧。
 */
void AutoControl_RunDamiaoSyncToTarget(float damiao03_target_pos,
                                       float damiao03_max_speed,
                                       float damiao02_target_pos,
                                       float damiao02_max_speed,
                                       uint8_t damiao01_enable,
                                       float damiao01_target_pos,
                                       float damiao01_max_speed)
{
    AutoControl_SendDamiaoTargetsOnce(
        damiao03_target_pos,
        damiao03_max_speed,
        damiao02_target_pos,
        damiao02_max_speed,
        damiao01_enable,
        damiao01_target_pos,
        damiao01_max_speed
    );
}

static int8_t AutoControl_GetSuctionRotatePose(int16_t ch9_val)
{
    if (ch9_val > AUTO_SUCTION_ROTATE_CH_POS_TH)
    {
        return AUTO_SUCTION_ROTATE_POSE_POS;
    }

    if ((ch9_val >= AUTO_SUCTION_ROTATE_CH_CENTER_LOW_TH) &&
        (ch9_val <= AUTO_SUCTION_ROTATE_CH_CENTER_HIGH_TH))
    {
        return AUTO_SUCTION_ROTATE_POSE_CENTER;
    }

    if ((ch9_val >= AUTO_SUCTION_ROTATE_CH_NEG_LOW_TH) &&
        (ch9_val <= AUTO_SUCTION_ROTATE_CH_NEG_HIGH_TH))
    {
        return AUTO_SUCTION_ROTATE_POSE_NEG;
    }

    if (ch9_val < AUTO_SUCTION_ROTATE_CH_EXTRA_NEG_TH)
    {
        return AUTO_SUCTION_ROTATE_POSE_EXTRA_NEG;
    }

    return AUTO_SUCTION_ROTATE_POSE_KEEP;
}

static float AutoControl_GetSuctionRotateTarget(int8_t pose)
{
    if (pose == AUTO_SUCTION_ROTATE_POSE_EXTRA_NEG)
    {
        return AUTO_SUCTION_ROTATE_EXTRA_NEG_POS;
    }
    if (pose == AUTO_SUCTION_ROTATE_POSE_NEG)
    {
        return AUTO_SUCTION_ROTATE_NEG_POS;
    }
    if (pose == AUTO_SUCTION_ROTATE_POSE_POS)
    {
        return AUTO_SUCTION_ROTATE_POS_POS;
    }
    return AUTO_SUCTION_ROTATE_CENTER_POS;
}

void AutoControl_ResetSuctionRotateByCh9(void)
{
    s_suction_rotate_pose = AUTO_SUCTION_ROTATE_POSE_UNKNOWN;
}

void AutoControl_UpdateSuctionRotateByCh9(int16_t ch9_val, uint8_t enable)
{
    int8_t next_pose;
    uint8_t enable_sent;

    if (enable == 0U)
    {
        AutoControl_ResetSuctionRotateByCh9();
        return;
    }

    next_pose = AutoControl_GetSuctionRotatePose(ch9_val);
    if (next_pose == AUTO_SUCTION_ROTATE_POSE_KEEP)
    {
        return;
    }

    enable_sent = (s_damiao01_enabled == 0U) ? 1U : 0U;
    CAN2_Send_DAMIAO_EnableCmd(AUTO_DAMIAO01_CAN_ID);
    s_damiao01_enabled = 1U;
    if (enable_sent != 0U)
    {
        vTaskDelay(pdMS_TO_TICKS(AUTO_DAMIAO_ENABLE_SETTLE_MS));
    }

    CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
        AUTO_DAMIAO01_CAN_ID,
        AutoControl_GetSuctionRotateTarget(next_pose),
        AUTO_SUCTION_ROTATE_MAX_SPEED
    );
    s_suction_rotate_pose = next_pose;
}

void AutoControl_RunHighCubeGrabPose(void)
{
    /* 夹取高处方块姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_HIGH_DAMIAO03_TARGET_POS,
        AUTO_CUBE_HIGH_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_HIGH_DAMIAO02_TARGET_POS,
        AUTO_CUBE_HIGH_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_HIGH_DAMIAO01_TARGET_POS,
        AUTO_CUBE_HIGH_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RunLowCubeGrabPose(void)
{
    /* 夹取低处方块姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_LOW_DAMIAO03_TARGET_POS,
        AUTO_CUBE_LOW_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_LOW_DAMIAO02_TARGET_POS,
        AUTO_CUBE_LOW_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_LOW_DAMIAO01_TARGET_POS,
        AUTO_CUBE_LOW_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RunPutCubeGrabPose(void)
{
    /* 侧吸姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_LATERAL_DAMIAO03_TARGET_POS,
        AUTO_CUBE_LATERAL_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_LATERAL_DAMIAO02_TARGET_POS,
        AUTO_CUBE_LATERAL_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_LATERAL_DAMIAO01_TARGET_POS,
        AUTO_CUBE_LATERAL_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RunTranCubeGrabPose(void)
{
    /* 吸取与放置之间的过渡姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_TRAN_DAMIAO03_TARGET_POS,
        AUTO_CUBE_TRAN_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_TRAN_DAMIAO02_TARGET_POS,
        AUTO_CUBE_TRAN_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_TRAN_DAMIAO01_TARGET_POS,
        AUTO_CUBE_TRAN_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RuninitialCubeGrabPose(void)
{
    /* 初始姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_ZERO_DAMIAO03_TARGET_POS,
        AUTO_CUBE_ZERO_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_ZERO_DAMIAO02_TARGET_POS,
        AUTO_CUBE_ZERO_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_ZERO_DAMIAO01_TARGET_POS,
        AUTO_CUBE_ZERO_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RunPUTmidCubeGrabPose(void)
{
    /* 放中间方块姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_PUTMID_DAMIAO03_TARGET_POS,
        AUTO_CUBE_PUTMID_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_PUTMID_DAMIAO02_TARGET_POS,
        AUTO_CUBE_PUTMID_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_PUTMID_DAMIAO01_TARGET_POS,
        AUTO_CUBE_PUTMID_DAMIAO01_MAX_SPEED
    );
}
void AutoControl_RunPUThighCubeGrabPose(void)
{
    /* 放高处方块姿态：只下发 0x03、0x02，0x01 由 ch9 控制。 */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_PUTHIGH_DAMIAO03_TARGET_POS,
        AUTO_CUBE_PUTHIGH_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_PUTHIGH_DAMIAO02_TARGET_POS,
        AUTO_CUBE_PUTHIGH_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_PUTHIGH_DAMIAO01_TARGET_POS,
        AUTO_CUBE_PUTHIGH_DAMIAO01_MAX_SPEED
    );
}

void AutoControl_RunPUThighReserveCubeGrabPose(void)
{
    /* ch6=7 reserved put-high cube pose: all-zero placeholder. */
    AutoControl_SendDamiaoTargetsOnce(
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO03_TARGET_POS,
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO03_MAX_SPEED,
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO02_TARGET_POS,
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO02_MAX_SPEED,
        0U,
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO01_TARGET_POS,
        AUTO_CUBE_PUTHIGH_RESERVE_DAMIAO01_MAX_SPEED
    );
}
uint8_t AutoControl_IsMotionRunning(void)
{
    return ((s_lift_state != AUTO_LIFT_IDLE) || (s_down_state != AUTO_DOWN_IDLE)) ? 1U : 0U;
}

void AutoControl_AbortAll(void)
{
    s_lift_state = AUTO_LIFT_IDLE;
    s_down_state = AUTO_DOWN_IDLE;
    s_lift_state_tick = 0U;
    s_down_state_tick = 0U;
    s_lift_started_drop_detect = 0U;
    s_chassis_speed_cmd_active = 0U;
    s_chassis_speed_cmd = 0;

    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);

    for (int i = 0; i < 5; i++)
    {
        motor3508_group.motors[i].target_speed = 0;
    }
}

void AutoControl_Process(void)
{
    const int16_t chassis_back_speed = -500; /* 底盘倒退速度，约为满速的 1/10 */
    const int16_t id5_half_pos_speed = -1150; /* 下楼时 ID5 小轮电机速度 */
    uint32_t now = HAL_GetTick();
    s_chassis_speed_cmd_active = 0U;
    s_chassis_speed_cmd = 0;

    switch (s_lift_state)
    {
        case AUTO_LIFT_IDLE:
            break;

        case AUTO_LIFT_WAIT_SETTLE:
            /* 气缸建立时间内持续保持 ID5 小轮停止，避免被主循环其它逻辑改写。 */
            AutoControl_SetChassisSpeedCmd(AUTO_LIFT_CHASSIS_FORWARD_SPEED);
            motor3508_group.motors[4].target_speed = 0;
            if ((uint32_t)(now - s_lift_state_tick) >= AUTO_CYLINDER_SETTLE_MS)
            {
                motor3508_group.motors[4].target_speed = AUTO_ID5_HALF_NEG_SPEED;
                s_lift_state = AUTO_LIFT_WAIT_DROP;
            }
            break;

        case AUTO_LIFT_WAIT_DROP:
        {
            uint16_t height_mm = tinyf6_distance;
            /* 上楼流程执行期间，每个周期持续写入 ID5 小轮自动速度。 */
            AutoControl_SetChassisSpeedCmd(AUTO_LIFT_CHASSIS_FORWARD_SPEED);
            motor3508_group.motors[4].target_speed = AUTO_ID5_HALF_NEG_SPEED;
            if (s_lift_started_drop_detect == 0U)
            {
                if (height_mm >= AUTO_HEIGHT_START_MM)
                {
                    s_lift_started_drop_detect = 1U;
                }
            }
            else if (height_mm <= AUTO_HEIGHT_END_MM)
            {
                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET); // 上楼到位后关闭上下楼梯气缸。
                motor3508_group.motors[4].target_speed = 0;
                s_lift_state = AUTO_LIFT_IDLE;
            }
            break;
        }

        default:
            s_lift_state = AUTO_LIFT_IDLE;
            break;
    }

    switch (s_down_state)
    {
        case AUTO_DOWN_IDLE:
            break;

        case AUTO_DOWN_WAIT_LOW:
            if ((tinyf6_distance < AUTO_HEIGHT_END_MM) &&
                (tinyf3_distance < AUTO_HEIGHT_END_MM))
            {
                AutoControl_SetChassisSpeedCmd(chassis_back_speed);
                s_down_state = AUTO_DOWN_BACKING;
            }
            break;

        case AUTO_DOWN_BACKING:
            /* 下楼倒退阶段；红外进入高位区域时立即停住底盘。 */
            if (tinyf6_distance > AUTO_HEIGHT_START_MM)
            {
                AutoControl_SetChassisSpeedCmd(0);
                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
                s_down_state_tick = now;
                s_down_state = AUTO_DOWN_WAIT_CYL_SETTLE;
            }
            else
            {
                AutoControl_SetChassisSpeedCmd(chassis_back_speed);
            }
            break;

        case AUTO_DOWN_WAIT_CYL_SETTLE:
            /* 与上楼共用同一个上下楼梯气缸(PF0)建立时间：拉高后先等待，再进入后续动作。 */
            AutoControl_SetChassisSpeedCmd(0);
            motor3508_group.motors[4].target_speed = 0;
            if ((uint32_t)(now - s_down_state_tick) >= AUTO_CYLINDER_SETTLE_MS)
            {
                motor3508_group.motors[4].target_speed = id5_half_pos_speed;
                s_down_state = AUTO_DOWN_WAIT_STOP;
            }
            break;

        case AUTO_DOWN_WAIT_STOP:
            /* 等待停止条件期间，底盘保持停止，只让 ID5 小轮动作。 */
            AutoControl_SetChassisSpeedCmd(0);
            motor3508_group.motors[4].target_speed = id5_half_pos_speed;
            if (tinyf3_distance > 250U)
            {
                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
                motor3508_group.motors[4].target_speed = 0;
                s_down_state_tick = now;
                s_down_state = AUTO_DOWN_BRAKE_PULSE;
            }
            break;

        case AUTO_DOWN_BRAKE_PULSE:
            /* 停止瞬间先给 ID5 小轮短时反向扭矩，帮助及时急停。 */
            AutoControl_SetChassisSpeedCmd(0);
            motor3508_group.motors[4].target_speed = AUTO_DOWN_BRAKE_SPEED;
            if ((uint32_t)(now - s_down_state_tick) >= AUTO_DOWN_BRAKE_MS)
            {
                AutoControl_SetChassisSpeedCmd(0);
                motor3508_group.motors[4].target_speed = 0;
                s_down_state = AUTO_DOWN_IDLE;
            }
            break;

        default:
            s_down_state = AUTO_DOWN_IDLE;
            break;
    }

}
