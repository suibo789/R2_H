#include "auto_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include "motor_3508.h"
#include "usart.h"

/*
 * 自动控制参数（可按实机调整）
 */
#define AUTO_HEIGHT_START_MM        250U     /* 高度上阈值（mm） */
#define AUTO_HEIGHT_END_MM          150U      /* 高度下阈值（mm） */
#define AUTO_ID5_HALF_NEG_SPEED     (-2500)  /* ID5小轮电机负向半速 */
#define AUTO_CYLINDER_SETTLE_MS     750U     /* 上下楼梯气缸(PF0)置位后等待时间(ms) */
#define AUTO_DOWN_BRAKE_SPEED       450       /* 下楼停止前的短时反向刹车速度 */
#define AUTO_DOWN_BRAKE_MS          120U      /* 反向刹车脉冲时间(ms) */
#define AUTO_SYNC_ID6_TOL_ECD       120       /* ID6吸盘升降电机到位误差阈值(ecd) */
#define AUTO_SYNC_MYACT_TOL_CDEG    100       /* 脉塔到位误差阈值(0.01°) */
#define AUTO_SYNC_TIMEOUT_MS         8000U    /* 同步任务超时(ms) */
    
#define AUTO_CUBE_HIGH_ID6_TARGET_ECD   (554021) /* 夹取高处方块：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_HIGH_MYACT_TARGET_CDEG 8900     /* 夹取高处方块：脉塔目标(0.01°) */
#define AUTO_CUBE_HIGH_MYACT_MAX_SPEED   110U      /* 夹取高处方块：脉塔速度 */
#define AUTO_CUBE_HIGH_DAMIAO_CAN_ID     0x01U    /* 夹取高处方块：达妙 CAN ID */
#define AUTO_CUBE_HIGH_DAMIAO_TARGET_POS (DAMIAO_ZERO_TARGET_ANGLE + 1.60) /* 夹取高处方块：达妙目标位置 */
#define AUTO_CUBE_HIGH_DAMIAO_MAX_SPEED  2.5f     /* 夹取高处方块：达妙速度 */

#define AUTO_CUBE_LOW_ID6_TARGET_ECD   (0) /* 夹取低处方块：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_LOW_MYACT_TARGET_CDEG 8900     /* 夹取低处方块：脉塔目标(0.01°) */
#define AUTO_CUBE_LOW_MYACT_MAX_SPEED   110U      /* 夹取低处方块：脉塔速度 */
#define AUTO_CUBE_LOW_DAMIAO_CAN_ID     0x01U    /* 夹取低处方块：达妙 CAN ID */
#define AUTO_CUBE_LOW_DAMIAO_TARGET_POS DAMIAO_ZERO_TARGET_ANGLE /* 夹取低处方块：达妙目标位置 */
#define AUTO_CUBE_LOW_DAMIAO_MAX_SPEED  2.5f     /* 夹取低处方块：达妙速度 */

#define AUTO_CUBE_PUT_ID6_TARGET_ECD   (234000) /* 放置方块：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_PUT_MYACT_TARGET_CDEG 0     /* 放置方块：脉塔目标(0.01°) */
#define AUTO_CUBE_PUT_MYACT_MAX_SPEED   110U      /* 放置方块：脉塔速度 */
#define AUTO_CUBE_PUT_DAMIAO_CAN_ID     0x01U    /* 放置方块：达妙 CAN ID */
#define AUTO_CUBE_PUT_DAMIAO_TARGET_POS (DAMIAO_ZERO_TARGET_ANGLE + 3.14f) /* 放置方块：达妙目标位置 */
#define AUTO_CUBE_PUT_DAMIAO_MAX_SPEED  2.5f     /* 放置方块：达妙速度 */

#define AUTO_CUBE_TRAN_ID6_TARGET_ECD   (234000) /* 过渡姿态：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_TRAN_MYACT_TARGET_CDEG 0     /* 过渡姿态：脉塔目标(0.01°) */
#define AUTO_CUBE_TRAN_MYACT_MAX_SPEED   110U      /* 过渡姿态：脉塔速度 */
#define AUTO_CUBE_TRAN_DAMIAO_CAN_ID     0x01U    /* 过渡姿态：达妙 CAN ID */
#define AUTO_CUBE_TRAN_DAMIAO_TARGET_POS DAMIAO_ZERO_TARGET_ANGLE /* 过渡姿态：达妙目标位置 */
#define AUTO_CUBE_TRAN_DAMIAO_MAX_SPEED  2.25f     /* 过渡姿态：达妙速度 */

#define AUTO_CUBE_ZERO_ID6_TARGET_ECD   (0) /* 初始姿态：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_ZERO_MYACT_TARGET_CDEG 0     /* 初始姿态：脉塔目标(0.01°) */
#define AUTO_CUBE_ZERO_MYACT_MAX_SPEED   110U      /* 初始姿态：脉塔速度 */
#define AUTO_CUBE_ZERO_DAMIAO_CAN_ID     0x01U    /* 初始姿态：达妙 CAN ID */
#define AUTO_CUBE_ZERO_DAMIAO_TARGET_POS DAMIAO_ZERO_TARGET_ANGLE /* 初始姿态：达妙目标位置 */
#define AUTO_CUBE_ZERO_DAMIAO_MAX_SPEED  3.6f     /* 初始姿态：达妙速度 */

#define AUTO_CUBE_PUTMID_ID6_TARGET_ECD   (355000) /* 放中间方块姿态：ID6吸盘升降电机目标(total_ecd) */
#define AUTO_CUBE_PUTMID_MYACT_TARGET_CDEG 0     /* 放中间方块姿态：脉塔目标(0.01°) */
#define AUTO_CUBE_PUTMID_MYACT_MAX_SPEED   110U      /* 放中间方块姿态：脉塔速度 */
#define AUTO_CUBE_PUTMID_DAMIAO_CAN_ID     0x01U    /* 放中间方块姿态：达妙 CAN ID */
#define AUTO_CUBE_PUTMID_DAMIAO_TARGET_POS DAMIAO_ZERO_TARGET_ANGLE /* 放中间方块姿态：达妙目标位置 */
#define AUTO_CUBE_PUTMID_DAMIAO_MAX_SPEED  3.6f     /* 放中间方块姿态：达妙速度 */

#define AUTO_SYNC_MYACT_CMD_PERIOD_MS   20U
#define AUTO_SYNC_MYACT_READ_PERIOD_MS  50U
#define AUTO_SYNC_DAMIAO_CMD_PERIOD_MS  20U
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

typedef struct
{
    uint8_t running;
    uint32_t start_tick;
    uint32_t myact_cmd_tick;
    uint32_t myact_read_tick;
    uint32_t damiao_cmd_tick;
    int32_t id6_target_ecd;
    int32_t myact_target_cdeg;
    uint16_t myact_max_speed;
    uint8_t damiao_enable;
    uint16_t damiao_can_id;
    float damiao_target_pos;
    float damiao_max_speed;
} AutoSyncTask_t;

static AutoSyncTask_t s_sync_task = {0};

static void AutoControl_StartSyncTask(int32_t id6_target_ecd,
                                      int32_t myact_target_cdeg,
                                      uint16_t myact_max_speed,
                                      uint8_t damiao_enable,
                                      uint16_t damiao_can_id,
                                      float damiao_target_pos,
                                      float damiao_max_speed)
{
    s_sync_task.running = 1U;
    s_sync_task.start_tick = HAL_GetTick();
    s_sync_task.myact_cmd_tick = 0U;
    s_sync_task.myact_read_tick = 0U;
    s_sync_task.damiao_cmd_tick = 0U;
    s_sync_task.id6_target_ecd = id6_target_ecd;
    s_sync_task.myact_target_cdeg = myact_target_cdeg;
    s_sync_task.myact_max_speed = myact_max_speed;
    s_sync_task.damiao_enable = damiao_enable;
    s_sync_task.damiao_can_id = damiao_can_id;
    s_sync_task.damiao_target_pos = damiao_target_pos;
    s_sync_task.damiao_max_speed = damiao_max_speed;

    /* 达妙使能只在任务启动时发送一次，避免周期内占满邮箱导致位置帧被丢 */
    if (damiao_enable != 0U)
    {
        CAN2_Send_DAMIAO_EnableCmd(damiao_can_id);
    }
}

static void AutoControl_SetChassisSpeedCmd(int16_t speed_cmd)
{
    s_chassis_speed_cmd = speed_cmd;
    s_chassis_speed_cmd_active = (speed_cmd == 0) ? 0U : 1U;
}

uint8_t AutoControl_GetChassisSpeedCmd(int16_t *speed_cmd)
{
    if (speed_cmd != NULL)
    {
        *speed_cmd = s_chassis_speed_cmd;
    }
    return s_chassis_speed_cmd_active;
}

static int32_t AutoControl_AbsS32(int32_t x)
{
    return (x >= 0) ? x : -x;
}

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
 * @brief 自动抬升动作：
 *        1) 将上下楼梯气缸(PF0)置 1
 *        2) 让 ID5小轮电机以负向半速运行
 *        3) 等待 tinyf6_distance 从起始阈值下降到结束阈值
 *        4) 将上下楼梯气缸(PF0)置 0，并停止 ID5小轮电机
 */
void AutoControl_RunLiftUntilHeightDrop(void)
{
    /* 最小改动：将原阻塞流程改为“触发后由 AutoControl_Process 周期推进” */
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
 * @brief 自动下楼动作：
 *        1) 等待红外高度小于 75mm
 *        2) 麦轮底盘给 1/10 满值负值倒退（ID1~ID4）
 *        3) 检测到红外测距大于 250mm 后，打开上下楼梯气缸(PF0)，ID5小轮电机半速正转
 *        4) 满足某个条件后，关闭上下楼梯气缸(PF0)并停止 ID5小轮电机与底盘
 */
void AutoControl_RunDownstairs(void)
{
    if ((s_down_state != AUTO_DOWN_IDLE) || (s_lift_state != AUTO_LIFT_IDLE))
    {
        return;
    }
    s_down_state = AUTO_DOWN_WAIT_LOW;
}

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
                                        float damiao_max_speed)
{
    AutoControl_StartSyncTask(
        id6_target_ecd,
        myact_target_cdeg,
        myact_max_speed,
        damiao_enable,
        damiao_can_id,
        damiao_target_pos,
        damiao_max_speed
    );
}

void AutoControl_RunHighCubeGrabPose(void)
{
    /* 夹取高处方块姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_HIGH_ID6_TARGET_ECD,
        AUTO_CUBE_HIGH_MYACT_TARGET_CDEG,
        AUTO_CUBE_HIGH_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_HIGH_DAMIAO_CAN_ID,
        AUTO_CUBE_HIGH_DAMIAO_TARGET_POS,
        AUTO_CUBE_HIGH_DAMIAO_MAX_SPEED
    );
}
void AutoControl_RunLowCubeGrabPose(void)
{
    /* 夹取低处方块姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_LOW_ID6_TARGET_ECD,
        AUTO_CUBE_LOW_MYACT_TARGET_CDEG,
        AUTO_CUBE_LOW_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_LOW_DAMIAO_CAN_ID,
        AUTO_CUBE_LOW_DAMIAO_TARGET_POS,
        AUTO_CUBE_LOW_DAMIAO_MAX_SPEED
    );
}

void AutoControl_RunPutCubeGrabPose(void)
{
    /* 放置方块到存储结构姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_PUT_ID6_TARGET_ECD,
        AUTO_CUBE_PUT_MYACT_TARGET_CDEG,
        AUTO_CUBE_PUT_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_PUT_DAMIAO_CAN_ID,
        AUTO_CUBE_PUT_DAMIAO_TARGET_POS,
        AUTO_CUBE_PUT_DAMIAO_MAX_SPEED
    );
}
void AutoControl_RunTranCubeGrabPose(void)
{
    /* 吸取与放置到存储结构之间的过渡姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_TRAN_ID6_TARGET_ECD,
        AUTO_CUBE_TRAN_MYACT_TARGET_CDEG,
        AUTO_CUBE_TRAN_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_TRAN_DAMIAO_CAN_ID,
        AUTO_CUBE_TRAN_DAMIAO_TARGET_POS,
        AUTO_CUBE_TRAN_DAMIAO_MAX_SPEED
    );
}
void AutoControl_RuninitialCubeGrabPose(void)
{
    /* 初始姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_ZERO_ID6_TARGET_ECD,
        AUTO_CUBE_ZERO_MYACT_TARGET_CDEG,
        AUTO_CUBE_ZERO_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_ZERO_DAMIAO_CAN_ID,
        AUTO_CUBE_ZERO_DAMIAO_TARGET_POS,
        AUTO_CUBE_ZERO_DAMIAO_MAX_SPEED
    );
}
void AutoControl_RunPUTmidCubeGrabPose(void)
{
    /* 放中间方块姿态 */
    AutoControl_StartSyncTask(
        AUTO_CUBE_PUTMID_ID6_TARGET_ECD,
        AUTO_CUBE_PUTMID_MYACT_TARGET_CDEG,
        AUTO_CUBE_PUTMID_MYACT_MAX_SPEED,
        1U,
        AUTO_CUBE_PUTMID_DAMIAO_CAN_ID,
        AUTO_CUBE_PUTMID_DAMIAO_TARGET_POS,
        AUTO_CUBE_PUTMID_DAMIAO_MAX_SPEED
    );
}
uint8_t AutoControl_IsID6AndMyActTaskRunning(void)
{
    return s_sync_task.running;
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
    s_sync_task.running = 0U;
    s_sync_task.damiao_enable = 0U;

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
    const int16_t chassis_back_speed = -500; /* 5000 的 1/10 负值 */
    const int16_t id5_half_pos_speed = 1150; /* 下楼 ID5小轮电机速度 */
    uint32_t now = HAL_GetTick();
    s_chassis_speed_cmd_active = 0U;
    s_chassis_speed_cmd = 0;

    switch (s_lift_state)
    {
        case AUTO_LIFT_IDLE:
            break;

        case AUTO_LIFT_WAIT_SETTLE:
            /* 建立时间内持续保持 ID5小轮电机停止，避免被主循环其他逻辑改写 */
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
            /* 上楼流程执行期间，每周期持续写入 ID5小轮电机自动速度 */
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
            /* 下楼倒退阶段，每周期持续保持底盘倒退速度 */
            AutoControl_SetChassisSpeedCmd(chassis_back_speed);
            if (tinyf6_distance > AUTO_HEIGHT_START_MM)
            {
                HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
                s_down_state_tick = now;
                s_down_state = AUTO_DOWN_WAIT_CYL_SETTLE;
            }
            break;

        case AUTO_DOWN_WAIT_CYL_SETTLE:
            /* 与上楼共用同一上下楼梯气缸(PF0)建立时间：拉高后先等待，再进入后续动作 */
            AutoControl_SetChassisSpeedCmd(chassis_back_speed);
            if ((uint32_t)(now - s_down_state_tick) >= AUTO_CYLINDER_SETTLE_MS)
            {
                motor3508_group.motors[4].target_speed = id5_half_pos_speed;
                s_down_state = AUTO_DOWN_WAIT_STOP;
            }
            break;

        case AUTO_DOWN_WAIT_STOP:
            /* 等待停止条件期间，持续保持“底盘倒退 + ID5小轮电机正向半速” */
            AutoControl_SetChassisSpeedCmd(chassis_back_speed);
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
            /* 停止瞬间先给短时反向扭矩，帮助及时刹住底盘 */
            AutoControl_SetChassisSpeedCmd(AUTO_DOWN_BRAKE_SPEED);
            if ((uint32_t)(now - s_down_state_tick) >= AUTO_DOWN_BRAKE_MS)
            {
                AutoControl_SetChassisSpeedCmd(0);
                s_down_state = AUTO_DOWN_IDLE;
            }
            break;

        default:
            s_down_state = AUTO_DOWN_IDLE;
            break;
    }

    if (s_sync_task.running != 0U)
    {
        int32_t myact_angle_cdeg = 0;
        int32_t id6_err;
        int32_t myact_err = 0;
        uint8_t myact_valid = 0U;
        uint8_t id6_done;
        uint8_t myact_done;

        /* 1) 持续写入 ID6吸盘升降电机位置环目标（total_ecd -> 角度） */
        motor3508_group.motors[5].target_angle =
            (int32_t)(s_sync_task.id6_target_ecd * 360.0f / ENCODER_MAX);

        /* 2) 持续下发脉塔目标并读取当前位置角度 */
        if ((s_sync_task.myact_cmd_tick == 0U) ||
            ((uint32_t)(now - s_sync_task.myact_cmd_tick) >= AUTO_SYNC_MYACT_CMD_PERIOD_MS))
        {
            CAN2_Send_MYACTUATOR_AbsolutePosition_ClosedLoop_ControlCmd(
                s_sync_task.myact_target_cdeg,
                s_sync_task.myact_max_speed
            );
            s_sync_task.myact_cmd_tick = now;
        }

        if ((s_sync_task.myact_read_tick == 0U) ||
            ((uint32_t)(now - s_sync_task.myact_read_tick) >= AUTO_SYNC_MYACT_READ_PERIOD_MS))
        {
            CAN2_Send_MYACTUATOR_ReadMultiTurnAngleCmd();
            s_sync_task.myact_read_tick = now;
        }
        myact_valid = CAN2_Get_MYACTUATOR_MultiTurnAngle(&myact_angle_cdeg);

        /* 3) 达妙目标：纳入同一同步任务 */
        if (s_sync_task.damiao_enable != 0U)
        {
            if ((s_sync_task.damiao_cmd_tick == 0U) ||
                ((uint32_t)(now - s_sync_task.damiao_cmd_tick) >= AUTO_SYNC_DAMIAO_CMD_PERIOD_MS))
            {
                CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
                    s_sync_task.damiao_can_id,
                    s_sync_task.damiao_target_pos,
                    s_sync_task.damiao_max_speed
                );
                s_sync_task.damiao_cmd_tick = now;
            }
        }

        id6_err = motor3508_group.motors[5].total_ecd - s_sync_task.id6_target_ecd;
        id6_done = (AutoControl_AbsS32(id6_err) <= AUTO_SYNC_ID6_TOL_ECD) ? 1U : 0U;

        if (myact_valid != 0U)
        {
            myact_err = myact_angle_cdeg - s_sync_task.myact_target_cdeg;
            myact_done = (AutoControl_AbsS32(myact_err) <= AUTO_SYNC_MYACT_TOL_CDEG) ? 1U : 0U;
        }
        else
        {
            myact_done = 0U;
        }

        if ((id6_done != 0U) && (myact_done != 0U))
        {
            s_sync_task.running = 0U;
        }
        else if ((uint32_t)(now - s_sync_task.start_tick) >= AUTO_SYNC_TIMEOUT_MS)
        {
            s_sync_task.running = 0U;
        }
    }
}
