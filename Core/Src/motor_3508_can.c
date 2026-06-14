#include "motor_3508.h"
#include "string.h"
#include "main.h"
#include <stdio.h>
#include <can.h>
#include "cmsis_os.h"
#include "comm_can.h"

// 全局变量定义
Motor3508_GroupTypeDef motor3508_group = {0};  // 初始化电机集合

/* ---------------- DM-IMU over CAN (minimal integration) ---------------- */
#define DMIMU_REG_ACCEL_DATA   1U
#define DMIMU_REG_GYRO_DATA    2U
#define DMIMU_REG_EULER_DATA   3U
#define DMIMU_REG_QUAT_DATA    4U
#define DMIMU_CMD_READ         0U

#define DMIMU_ACCEL_MIN       (-235.2f)
#define DMIMU_ACCEL_MAX       (235.2f)
#define DMIMU_GYRO_MIN        (-34.88f)
#define DMIMU_GYRO_MAX        (34.88f)
#define DMIMU_PITCH_MIN       (-90.0f)
#define DMIMU_PITCH_MAX       (90.0f)
#define DMIMU_YAW_MIN         (-180.0f)
#define DMIMU_YAW_MAX         (180.0f)
#define DMIMU_ROLL_MIN        (-180.0f)
#define DMIMU_ROLL_MAX        (180.0f)
#define DMIMU_QUAT_MIN        (-1.0f)
#define DMIMU_QUAT_MAX        (1.0f)

typedef struct {
    CAN_HandleTypeDef *hcan;
    uint16_t imu_can_id;
    uint16_t mst_can_id;
    float pitch;
    float yaw;
    float roll;
    float gyro[3];
    float accel[3];
    float quat[4];
    uint8_t has_euler;
    uint8_t has_gyro;
    uint8_t has_accel;
    uint8_t online;
    uint32_t last_update_ms;
} DMIMU_CAN_State_t;

static DMIMU_CAN_State_t g_dmimu = {0};

typedef struct {
    int32_t angle_cdeg;      // 多圈角度，单位0.01°
    int16_t torque_current;  // 0x9C 转矩电流原始值，协议单位通常为0.01A
    int16_t speed_dps;       // 0x9C 回包速度
    uint16_t encoder;        // 0x9C 回包编码器
    uint8_t has_angle;       // 是否收到过有效角度回包
    uint8_t has_status2;     // 是否收到过有效0x9C状态2回包
    uint32_t last_update_ms; // 最近一次角度更新时间戳
    uint32_t status2_update_ms;
} MYACTUATOR_CAN_State_t;

static MYACTUATOR_CAN_State_t g_myactuator = {0};

#define DAMIAO_FEEDBACK_MASTER_ID  0x000U
#define DAMIAO_FEEDBACK_T_MAX      18.0f
#define DAMIAO_MOTOR_ID_MAX        15U

typedef struct {
    volatile uint16_t torque_raw;
    volatile uint32_t update_ms;
    volatile uint8_t valid;
} DAMIAO_CAN_Feedback_t;

typedef struct {
    float position;
    float velocity;
    uint8_t valid;
} DAMIAO_CAN_Command_t;

static DAMIAO_CAN_Feedback_t g_damiao_feedback[DAMIAO_MOTOR_ID_MAX + 1U] = {0};
static DAMIAO_CAN_Command_t g_damiao_command[DAMIAO_MOTOR_ID_MAX + 1U] = {0};

static void CAN2_Send_MYACTUATOR_SimpleCmd(uint8_t cmd);


static float DMIMU_UintToFloat(uint32_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    uint32_t max_int = (1UL << bits) - 1UL;
    return ((float)x_int) * span / (float)max_int + x_min;
}

static void DMIMU_CAN_SendCmd(uint8_t reg_id, uint8_t rw, uint32_t data)
{
    uint8_t tx_data[8] = {0xCC, reg_id, rw, 0xDD, 0, 0, 0, 0};
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox = 0;

    if (g_dmimu.hcan == NULL) {
        return;
    }

    tx_data[4] = (uint8_t)(data & 0xFFU);
    tx_data[5] = (uint8_t)((data >> 8) & 0xFFU);
    tx_data[6] = (uint8_t)((data >> 16) & 0xFFU);
    tx_data[7] = (uint8_t)((data >> 24) & 0xFFU);

    tx_header.StdId = g_dmimu.imu_can_id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(g_dmimu.hcan) > 0U) {
        (void)HAL_CAN_AddTxMessage(g_dmimu.hcan, &tx_header, tx_data, &tx_mailbox);
    }
}

static void DMIMU_CAN_ParseFrame(CAN_HandleTypeDef *hcan, uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    uint16_t v0, v1, v2;

    if (g_dmimu.hcan == NULL) {
        return;
    }
    if (hcan != g_dmimu.hcan) {
        return;
    }
    if ((uint16_t)std_id != g_dmimu.mst_can_id) {
        return;
    }

    if (dlc < 8U) {
        return;
    }

    g_dmimu.online = 1U;
    g_dmimu.last_update_ms = HAL_GetTick();

    switch (data[0]) {
        case DMIMU_REG_ACCEL_DATA:
            v0 = ((uint16_t)data[3] << 8) | data[2];
            v1 = ((uint16_t)data[5] << 8) | data[4];
            v2 = ((uint16_t)data[7] << 8) | data[6];
            g_dmimu.accel[0] = DMIMU_UintToFloat(v0, DMIMU_ACCEL_MIN, DMIMU_ACCEL_MAX, 16);
            g_dmimu.accel[1] = DMIMU_UintToFloat(v1, DMIMU_ACCEL_MIN, DMIMU_ACCEL_MAX, 16);
            g_dmimu.accel[2] = DMIMU_UintToFloat(v2, DMIMU_ACCEL_MIN, DMIMU_ACCEL_MAX, 16);
            g_dmimu.has_accel = 1U;
            break;

        case DMIMU_REG_GYRO_DATA:
            v0 = ((uint16_t)data[3] << 8) | data[2];
            v1 = ((uint16_t)data[5] << 8) | data[4];
            v2 = ((uint16_t)data[7] << 8) | data[6];
            g_dmimu.gyro[0] = DMIMU_UintToFloat(v0, DMIMU_GYRO_MIN, DMIMU_GYRO_MAX, 16);
            g_dmimu.gyro[1] = DMIMU_UintToFloat(v1, DMIMU_GYRO_MIN, DMIMU_GYRO_MAX, 16);
            g_dmimu.gyro[2] = DMIMU_UintToFloat(v2, DMIMU_GYRO_MIN, DMIMU_GYRO_MAX, 16);
            g_dmimu.has_gyro = 1U;
            break;

        case DMIMU_REG_EULER_DATA:
            v0 = ((uint16_t)data[3] << 8) | data[2];
            v1 = ((uint16_t)data[5] << 8) | data[4];
            v2 = ((uint16_t)data[7] << 8) | data[6];
            g_dmimu.pitch = DMIMU_UintToFloat(v0, DMIMU_PITCH_MIN, DMIMU_PITCH_MAX, 16);
            g_dmimu.yaw = DMIMU_UintToFloat(v1, DMIMU_YAW_MIN, DMIMU_YAW_MAX, 16);
            g_dmimu.roll = DMIMU_UintToFloat(v2, DMIMU_ROLL_MIN, DMIMU_ROLL_MAX, 16);
            g_dmimu.has_euler = 1U;
            break;

        case DMIMU_REG_QUAT_DATA:
        {
            uint16_t w = ((uint16_t)data[1] << 6) | ((data[2] & 0xF8U) >> 2);
            uint16_t x = ((uint16_t)(data[2] & 0x03U) << 12) | ((uint16_t)data[3] << 4) | ((data[4] & 0xF0U) >> 4);
            uint16_t y = ((uint16_t)(data[4] & 0x0FU) << 10) | ((uint16_t)data[5] << 2) | ((data[6] & 0xC0U) >> 6);
            uint16_t z = ((uint16_t)(data[6] & 0x3FU) << 8) | data[7];
            g_dmimu.quat[0] = DMIMU_UintToFloat(w, DMIMU_QUAT_MIN, DMIMU_QUAT_MAX, 14);
            g_dmimu.quat[1] = DMIMU_UintToFloat(x, DMIMU_QUAT_MIN, DMIMU_QUAT_MAX, 14);
            g_dmimu.quat[2] = DMIMU_UintToFloat(y, DMIMU_QUAT_MIN, DMIMU_QUAT_MAX, 14);
            g_dmimu.quat[3] = DMIMU_UintToFloat(z, DMIMU_QUAT_MIN, DMIMU_QUAT_MAX, 14);
            break;
        }

        default:
            break;
    }
}


/**
 * @brief  解析脉塔电机 0x92 回包（读取多圈绝对角度）
 * @param  hcan: 当前接收CAN句柄
 * @param  std_id: 当前帧标准ID
 * @param  data: 数据域
 * @param  dlc: 数据长度
 * @note   协议中 Data[4..7] 为小端 int32_t，单位 0.01°
 */
static void MYACTUATOR_CAN_ParseFrame(CAN_HandleTypeDef *hcan, uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    if (hcan != &hcan2) {
        return;
    }
    if (dlc < 8U) {
        return;
    }
    if ((std_id == 0x200U) || (std_id == 0x1FFU)) {
        return;
    }

    if (data[0] == 0x92U) {
        if ((data[1] != 0x00U) || (data[2] != 0x00U) || (data[3] != 0x00U)) {
            return;
        }

        g_myactuator.angle_cdeg = (int32_t)(
            ((uint32_t)data[4]) |
            ((uint32_t)data[5] << 8) |
            ((uint32_t)data[6] << 16) |
            ((uint32_t)data[7] << 24)
        );
        g_myactuator.has_angle = 1U;
        g_myactuator.last_update_ms = HAL_GetTick();
    } else if (data[0] == 0x9CU) {
        g_myactuator.torque_current = (int16_t)(((uint16_t)data[3] << 8) | data[2]);
        g_myactuator.speed_dps = (int16_t)(((uint16_t)data[5] << 8) | data[4]);
        g_myactuator.encoder = (uint16_t)(((uint16_t)data[7] << 8) | data[6]);
        g_myactuator.has_status2 = 1U;
        g_myactuator.status2_update_ms = HAL_GetTick();
    }
}
void CAN2_Send_MYACTUATOR_ReadMotorStatus2Cmd(void)
{
    CAN2_Send_MYACTUATOR_SimpleCmd(0x9C);
}

uint8_t CAN2_Get_MYACTUATOR_TorqueCurrent(int16_t *torque_current)
{
    if (g_myactuator.has_status2 == 0U) {
        return 0U;
    }
    if (torque_current != NULL) {
        *torque_current = g_myactuator.torque_current;
    }
    return 1U;
}

static void DAMIAO_CAN_ParseFeedback(CAN_HandleTypeDef *hcan,
                                     uint32_t std_id,
                                     const uint8_t *data,
                                     uint8_t dlc)
{
    uint8_t motor_id;

    if ((hcan != &hcan2) ||
        (std_id != DAMIAO_FEEDBACK_MASTER_ID) ||
        (data == NULL) ||
        (dlc < 6U)) {
        return;
    }

    motor_id = data[0] & 0x0FU;
    if ((motor_id == 0U) || (motor_id > DAMIAO_MOTOR_ID_MAX)) {
        return;
    }

    g_damiao_feedback[motor_id].torque_raw =
        (uint16_t)((((uint16_t)data[4] & 0x0FU) << 8U) | data[5]);
    g_damiao_feedback[motor_id].update_ms = HAL_GetTick();
    g_damiao_feedback[motor_id].valid = 1U;
}

uint8_t CAN2_Get_DAMIAO_Torque(uint8_t motor_id, float *torque_nm, uint32_t *update_ms)
{
    uint16_t torque_raw;
    uint32_t timestamp;

    if ((motor_id == 0U) ||
        (motor_id > DAMIAO_MOTOR_ID_MAX) ||
        (g_damiao_feedback[motor_id].valid == 0U)) {
        return 0U;
    }

    torque_raw = g_damiao_feedback[motor_id].torque_raw;
    timestamp = g_damiao_feedback[motor_id].update_ms;

    if (torque_nm != NULL) {
        *torque_nm = ((float)torque_raw * (2.0f * DAMIAO_FEEDBACK_T_MAX) / 4095.0f)
                   - DAMIAO_FEEDBACK_T_MAX;
    }
    if (update_ms != NULL) {
        *update_ms = timestamp;
    }
    return 1U;
}

/**
 * @brief  3508电机CAN初始化（配置波特率1Mbps，标准帧，滤波器）
 * @note   需在CubeMX中开启CAN1时钟，或手动使能
// */

/**
 * @brief  CAN接收FIFO0中断回调函数（区分CAN1/CAN2）
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        // 检查是否是3508电机的反馈ID (0x201 ~ 0x208)
        if (rx_header.StdId >= CAN_3508_FEEDBACK_BASE && rx_header.StdId <= CAN_3508_FEEDBACK_BASE + 7) {
            // 调用解析函数，并传入CAN总线句柄
            Motor3508_ParseFeedback(hcan, rx_header.StdId, rx_data);
        }
        // 解析脉塔电机回包（0x92 读取多圈绝对角度）
        MYACTUATOR_CAN_ParseFrame(hcan, rx_header.StdId, rx_data, rx_header.DLC);
        // 解析 4305 comm_can 移植模块回包
        CommCan_ParseRxFrame(hcan, &rx_header, rx_data);
        // 达妙反馈帧：D4低4位和D5组成12位扭矩值。
        DAMIAO_CAN_ParseFeedback(hcan, rx_header.StdId, rx_data, rx_header.DLC);
        // IMU回包与3508共用同一接收回调：按绑定的hcan和mst_id过滤
        DMIMU_CAN_ParseFrame(hcan, rx_header.StdId, rx_data, rx_header.DLC);
    }
}

/**
 * @brief  解析3508电机反馈数据
 * @param  hcan: 产生中断的CAN总线句柄 (CAN1或CAN2)
 * @param  std_id: CAN标准ID (0x201~0x208)
 * @param  data: 接收的8字节数据
 */
void Motor3508_ParseFeedback(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t *data) {
    // 1. 从反馈ID中提取物理ID
    uint8_t physical_id = std_id - CAN_3508_FEEDBACK_BASE + 1; // +1 because ID=0x201 -> physical_id=1

    // 2. 根据 "CAN总线" 和 "物理ID" 查找对应的 "逻辑电机ID"
    Motor_Logic_ID logic_id = MOTOR_LOGIC_COUNT; // 初始化为无效值
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
        if (motor_id_map[i].can_handle == hcan && motor_id_map[i].physical_id == physical_id) {
            logic_id = (Motor_Logic_ID)i;
            break;
        }
    }

    // 如果没找到，说明这个ID不在我们的映射表中，直接返回
    if (logic_id == MOTOR_LOGIC_COUNT) {
        // printf("Unknown motor: CAN%c, Physical ID=%d\n", (hcan->Instance == CAN1) ? '1' : '2', physical_id);
        return;
    }
    
    // 3. 现在我们有了正确的逻辑ID，可以更新电机状态了
    Motor3508_HandleTypeDef *motor = &motor3508_group.motors[logic_id];

    motor->ecd = (data[0] << 8) | data[1];
    motor->speed = (data[2] << 8) | data[3];
    motor->current = (data[4] << 8) | data[5];
    motor->temp = data[6];

    Motor3508_CalcTotalECD(motor);
    
    // 调试信息，确认映射是否正确
    // printf("Logic ID=%d, Speed=%d\n", logic_id + 1, motor->speed);
}

/**
 * @brief  按总线分组，提取电机CAN电流指令（物理ID 1-6对应逻辑电机）
 * @param  hcan: CAN总线句柄（&hcan1 / &hcan2）
 * @param  cmd_buf: 输出缓冲区（长度6，对应物理ID 1-6的指令）
 */
static void Motor3508_GetCmdByCAN(CAN_HandleTypeDef* hcan, int16_t cmd_buf[6]) {
    memset(cmd_buf, 0, sizeof(int16_t) * 6);  // 初始化0
    
    // 遍历所有逻辑电机，按总线筛选并填充到物理ID对应的位置
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
        if (motor_id_map[i].can_handle == hcan) {
            uint8_t physical_id = motor_id_map[i].physical_id;  // 物理ID 1-6
            if (physical_id >= 1 && physical_id <= 6) {
                // 物理ID 1→索引0，物理ID 6→索引5
                cmd_buf[physical_id - 1] = motor3508_group.motors[i].can_cmd;
            }
        }
    }
}

/**
 * @brief  按C620协议发送所有电机CAN电流指令（CAN1+CAN2）
 * @note   每个总线分两帧：0x200（物理1-4）、0x1FF（物理5-8）
 */
void Motor3508_Send_All_Cmd(void) {
    // 定义两个总线的控制ID（从映射表获取）
    const CAN_Ctrl_ID_Map* can1_ctrl = &can_ctrl_id_map[0];
    const CAN_Ctrl_ID_Map* can2_ctrl = &can_ctrl_id_map[1];
    
    // ------------------- 处理CAN1总线 -------------------
    int16_t can1_cmd[6] = {0};  // CAN1物理ID 1-6的指令
    Motor3508_GetCmdByCAN(&hcan1, can1_cmd);
    
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox;
    HAL_StatusTypeDef status;
    
    // ① CAN1第一帧：ID=0x200，物理ID 1-4（对应can1_cmd[0]-[3]）
    tx_header.StdId = can1_ctrl->ctrl_id1;  // 0x200
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;  // 固定8字节
    tx_header.TransmitGlobalTime = DISABLE;
    
    // 打包物理1-4的指令（高字节在前，低字节在后）
    tx_data[0] = (can1_cmd[0] >> 8) & 0xFF;  // 物理1（逻辑1）
    tx_data[1] = can1_cmd[0] & 0xFF;
    tx_data[2] = (can1_cmd[1] >> 8) & 0xFF;  // 物理2（逻辑2）
    tx_data[3] = can1_cmd[1] & 0xFF;
    tx_data[4] = (can1_cmd[2] >> 8) & 0xFF;  // 物理3（逻辑3）
    tx_data[5] = can1_cmd[2] & 0xFF;
    tx_data[6] = (can1_cmd[3] >> 8) & 0xFF;  // 物理4（逻辑4）
    tx_data[7] = can1_cmd[3] & 0xFF;
    
    // 发送第一帧（带重试机制，提高可靠性）
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN1 0x200发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN1邮箱忙，跳过第一帧\r\n");
    }
    
    // ② CAN1第二帧：ID=0x1FF，物理ID 5-6（对应can1_cmd[4]-[5]）
    tx_header.StdId = can1_ctrl->ctrl_id2;  // 0x1FF
    memset(tx_data, 0, 8);  // 空闲通道填0
    
    // 打包物理5-6的指令
    tx_data[0] = (can1_cmd[4] >> 8) & 0xFF;  // 物理5（逻辑5）
    tx_data[1] = can1_cmd[4] & 0xFF;
    tx_data[2] = (can1_cmd[5] >> 8) & 0xFF;  // 物理6（逻辑6）
    tx_data[3] = can1_cmd[5] & 0xFF;
	tx_data[4] = (0>> 8) & 0xFF;  // 物理5（逻辑5）
    tx_data[5] = 0 & 0xFF;
    tx_data[6] = (0 >> 8) & 0xFF;  // 物理6（逻辑6）
    tx_data[7] = 0 & 0xFF;	
	
	
	
    
    // 发送第二帧
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN1 0x1FF发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN1邮箱忙，跳过第二帧\r\n");
    }
    
    // ------------------- 处理CAN2总线（逻辑完全相同） -------------------
    int16_t can2_cmd[6] = {0};  // CAN2物理ID 1-6的指令（映射逻辑7-12）
    Motor3508_GetCmdByCAN(&hcan2, can2_cmd);
    
    // ① CAN2第一帧：ID=0x200，物理ID 1-4（对应逻辑7、8、9、10）
    tx_header.StdId = can2_ctrl->ctrl_id1;  // 0x200（CAN2独立使用）
    tx_data[0] = (can2_cmd[0] >> 8) & 0xFF;  // 物理1（逻辑7）
    tx_data[1] = can2_cmd[0] & 0xFF;
    tx_data[2] = (can2_cmd[1] >> 8) & 0xFF;  // 物理2（逻辑8）
    tx_data[3] = can2_cmd[1] & 0xFF;
    tx_data[4] = (can2_cmd[2] >> 8) & 0xFF;  // 物理3（逻辑9）
    tx_data[5] = can2_cmd[2] & 0xFF;
    tx_data[6] = (can2_cmd[3] >> 8) & 0xFF;  // 物理4（逻辑10）
    tx_data[7] = can2_cmd[3] & 0xFF;
    
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_header, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x200发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过第一帧\r\n");
    }
    
    // ② CAN2第二帧：ID=0x1FF，物理ID 5-6（对应逻辑11、12）
    tx_header.StdId = can2_ctrl->ctrl_id2;  // 0x1FF（CAN2独立使用）
    memset(tx_data, 0, 8);
    
    tx_data[0] = (can2_cmd[4] >> 8) & 0xFF;  // 物理5（逻辑11）
    tx_data[1] = can2_cmd[4] & 0xFF;
    tx_data[2] = (can2_cmd[5] >> 8) & 0xFF;  // 物理6（逻辑12）
    tx_data[3] = can2_cmd[5] & 0xFF;
    
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_header, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x1FF发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过第二帧\r\n");
    }
}
/**
 * @brief  脉塔电机的绝对位置发送函数
 * @note   angleControl为36000代表实际角度360°；maxSpeed为每秒转动度数：
 */
void CAN2_Send_MYACTUATOR_AbsolutePosition_ClosedLoop_ControlCmd(int32_t angleControl, uint16_t maxSpeed)
{
	uint32_t tx_mailbox;
	HAL_StatusTypeDef status;
	uint8_t tx_data[8] = {0};
    CAN_TxHeaderTypeDef tx_msg;
    tx_msg.StdId = 0x280; 
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 8;  // 固定8字节
    tx_msg.TransmitGlobalTime = DISABLE;
    
    // 根据协议定义填充数据域
    tx_data[0] = 0xA4;          // 命令字节 (固定值)
    tx_data[1] = 0x00;          // NULL (固定填充0x00)
    
    // 最大速度分高低字节（小端序）
    tx_data[2] = (uint8_t)(maxSpeed);      // 速度低字节
    tx_data[3] = (uint8_t)(maxSpeed >> 8); // 速度高字节
    
    // 位置控制分四个字节（小端序）
    tx_data[4] = (uint8_t)(angleControl);      // 位置最低字节
    tx_data[5] = (uint8_t)(angleControl >> 8);
    tx_data[6] = (uint8_t)(angleControl >> 16);
    tx_data[7] = (uint8_t)(angleControl >> 24); // 位置最高字节
    
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_msg, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x200发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过第一帧\r\n");
    }  // 执行发送
}
void CAN2_Send_MYACTUATOR_SpeedControlCmd(int32_t speedControl)
{
	uint32_t tx_mailbox;
	HAL_StatusTypeDef status;
	uint8_t tx_data[8] = {0};
    CAN_TxHeaderTypeDef tx_msg;
    tx_msg.StdId = 0x280; 
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 8;  // 固定8字节
    tx_msg.TransmitGlobalTime = DISABLE;
	
    tx_data[0] = 0xA2;
    tx_data[1] = 0x00;
    tx_data[2] = 0x00;
    tx_data[3] = 0x00;
    tx_data[4] = (uint8_t)(speedControl);
    tx_data[5] = (uint8_t)(speedControl >> 8);
    tx_data[6] = (uint8_t)(speedControl >> 16);
    tx_data[7] = (uint8_t)(speedControl >> 24);
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_msg, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x200发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过第一帧\r\n");
    }  // 执行发送
}

/**
 * @brief  发送读取脉塔多圈绝对角度命令（0x92）
 */
void CAN2_Send_MYACTUATOR_ReadMultiTurnAngleCmd(void)
{
    uint32_t tx_mailbox;
    HAL_StatusTypeDef status;
    uint8_t tx_data[8] = {0};
    CAN_TxHeaderTypeDef tx_msg;

    tx_msg.StdId = 0x280;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 8;
    tx_msg.TransmitGlobalTime = DISABLE;

    tx_data[0] = 0x92;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_msg, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x280 read angle发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过read angle cmd\r\n");
    }
}

/**
 * @brief  获取最近一次脉塔角度回包值
 * @param  angle_cdeg: 输出角度（单位0.01°）
 * @retval 1=已有有效值，0=尚未收到回包
 */
uint8_t CAN2_Get_MYACTUATOR_MultiTurnAngle(int32_t *angle_cdeg)
{
    if (g_myactuator.has_angle == 0U) {
        return 0U;
    }
    if (angle_cdeg != NULL) {
        *angle_cdeg = g_myactuator.angle_cdeg;
    }
    return 1U;
}

static void CAN2_Send_MYACTUATOR_SimpleCmd(uint8_t cmd)
{
    uint32_t tx_mailbox;
    HAL_StatusTypeDef status;
    uint8_t tx_data[8] = {0};
    CAN_TxHeaderTypeDef tx_msg;

    tx_msg.StdId = 0x280;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 8;
    tx_msg.TransmitGlobalTime = DISABLE;

    tx_data[0] = cmd;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_msg, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 0x280 simple cmd发送失败: %d\r\n", status);
        }
    } else {
//        printf("CAN2邮箱忙，跳过simple cmd\r\n");
    }
}

void CAN2_Send_MYACTUATOR_SetCurrentPositionAsZeroCmd(void)
{
    // 协议命令：设当前位置为零点
    CAN2_Send_MYACTUATOR_SimpleCmd(0x64);
}

void CAN2_Send_MYACTUATOR_SystemResetCmd(void)
{
    // 协议命令：系统复位，使新零点配置生效
    CAN2_Send_MYACTUATOR_SimpleCmd(0x76);
}

void CAN2_Send_MYACTUATOR_StopCmd(void)
{
    // 协议命令：电机停止
    CAN2_Send_MYACTUATOR_SimpleCmd(0x81);
}

void CAN2_Send_MYACTUATOR_BrakeLockCmd(void)
{
    // 协议命令：锁定刹车
    CAN2_Send_MYACTUATOR_SimpleCmd(0x78);
}

void CAN2_Send_MYACTUATOR_BrakeReleaseCmd(void)
{
    // 协议命令：释放刹车
    CAN2_Send_MYACTUATOR_SimpleCmd(0x77);
}

/**
 * @brief  初始化 DM-IMU CAN 绑定关系（上电后调用1次）
 * @param  imu_can_id: 发送给IMU的目标ID（示例协议常用0x01）
 * @param  mst_can_id: IMU回传给主控的ID（示例协议常用0x11）
 * @param  hcan: IMU所在CAN口句柄（&hcan1 或 &hcan2）
 * @note   仅建立软件绑定，不会主动发送请求
 */
static void CAN2_Send_DAMIAO_Frame(uint16_t can_id, uint8_t tx_data[8])
{
    uint32_t tx_mailbox;
    HAL_StatusTypeDef status;
    CAN_TxHeaderTypeDef tx_msg;

    tx_msg.StdId = can_id;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 8;
    tx_msg.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0U) {
        status = HAL_CAN_AddTxMessage(&hcan2, &tx_msg, tx_data, &tx_mailbox);
        if (status != HAL_OK) {
//            printf("CAN2 DAMIAO send fail: %d\r\n", status);
        }
    } else {
//        printf("CAN2 mailbox busy, skip DAMIAO cmd\r\n");
    }
}

void CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(uint16_t can_id, float p_des, float v_des)
{
    uint8_t tx_data[8] = {0};
    uint16_t ctrl_id = (uint16_t)(can_id + 0x100U);

    /* 协议: 位置速度模式控制帧
     * StdId = 0x100 + ID
     * D[0..3] = p_des(float, little-endian)
     * D[4..7] = v_des(float, little-endian)
     */
    memcpy(&tx_data[0], &p_des, sizeof(float));
    memcpy(&tx_data[4], &v_des, sizeof(float));

    if ((can_id > 0U) && (can_id <= DAMIAO_MOTOR_ID_MAX)) {
        g_damiao_command[can_id].position = p_des;
        g_damiao_command[can_id].velocity = v_des;
        g_damiao_command[can_id].valid = 1U;
    }

    CAN2_Send_DAMIAO_Frame(ctrl_id, tx_data);
}

uint8_t CAN2_Refresh_DAMIAO_PositionVelocityCmd(uint8_t motor_id)
{
    if ((motor_id == 0U) ||
        (motor_id > DAMIAO_MOTOR_ID_MAX) ||
        (g_damiao_command[motor_id].valid == 0U)) {
        return 0U;
    }

    CAN2_Send_DAMIAO_AbsolutePosition_ClosedLoop_ControlCmd(
        motor_id,
        g_damiao_command[motor_id].position,
        g_damiao_command[motor_id].velocity
    );
    return 1U;
}

void CAN2_Send_DAMIAO_SetCurrentPositionAsZeroCmd(uint16_t can_id)
{
    /* 达妙系统命令：当前位置设为零点，D0~D6=FF，D7=FE */
    uint8_t tx_data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU};
    CAN2_Send_DAMIAO_Frame(can_id, tx_data);
}

void CAN2_Send_DAMIAO_SavePositionZeroToFlashCmd(uint16_t can_id)
{
    /* 协议4.7: 保存位置零点，D0~D7 = FF FF FF FF FF FF FF FE */
    uint8_t tx_data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU};
    CAN2_Send_DAMIAO_Frame(can_id, tx_data);
}

void CAN2_Send_DAMIAO_SetPIDParamCmd(uint16_t can_id, uint8_t param_index, float param_value, uint8_t save_to_rom)
{
    uint8_t tx_data[8] = {0};
    uint32_t raw = 0U;

    tx_data[0] = (save_to_rom != 0U) ? 0x32U : 0x31U;
    tx_data[1] = param_index;
    tx_data[2] = 0x00U;
    tx_data[3] = 0x00U;
    memcpy(&raw, &param_value, sizeof(raw));
    tx_data[4] = (uint8_t)(raw & 0xFFU);
    tx_data[5] = (uint8_t)((raw >> 8) & 0xFFU);
    tx_data[6] = (uint8_t)((raw >> 16) & 0xFFU);
    tx_data[7] = (uint8_t)((raw >> 24) & 0xFFU);

    CAN2_Send_DAMIAO_Frame(can_id, tx_data);
}

void CAN2_Send_DAMIAO_EnableCmd(uint16_t can_id)
{
    uint8_t tx_data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU};
    CAN2_Send_DAMIAO_Frame(can_id, tx_data);
}

void DMIMU_CAN_Init(uint16_t imu_can_id, uint16_t mst_can_id, CAN_HandleTypeDef *hcan)
{
    memset(&g_dmimu, 0, sizeof(g_dmimu));
    g_dmimu.imu_can_id = imu_can_id;
    g_dmimu.mst_can_id = mst_can_id;
    g_dmimu.hcan = hcan;
}

/**
 * @brief 请求IMU返回欧拉角（pitch/yaw/roll）
 * @note  建议在周期任务中调用（例如10ms~20ms）
 */
void DMIMU_CAN_RequestEuler(void)
{
    DMIMU_CAN_SendCmd(DMIMU_REG_EULER_DATA, DMIMU_CMD_READ, 0U);
}

/**
 * @brief 请求IMU返回角速度（gx/gy/gz）
 */
void DMIMU_CAN_RequestGyro(void)
{
    DMIMU_CAN_SendCmd(DMIMU_REG_GYRO_DATA, DMIMU_CMD_READ, 0U);
}

/**
 * @brief 请求IMU返回加速度（ax/ay/az）
 */
void DMIMU_CAN_RequestAccel(void)
{
    DMIMU_CAN_SendCmd(DMIMU_REG_ACCEL_DATA, DMIMU_CMD_READ, 0U);
}

/**
 * @brief 请求IMU返回四元数
 */
void DMIMU_CAN_RequestQuat(void)
{
    DMIMU_CAN_SendCmd(DMIMU_REG_QUAT_DATA, DMIMU_CMD_READ, 0U);
}

/**
 * @brief 读取欧拉角数据
 * @param pitch: 输出俯仰角，可传NULL
 * @param yaw:   输出航向角，可传NULL
 * @param roll:  输出横滚角，可传NULL
 * @retval 1=已有有效数据，0=尚未收到欧拉角回包
 */
uint8_t DMIMU_CAN_GetEuler(float *pitch, float *yaw, float *roll)
{
    if (g_dmimu.has_euler == 0U) {
        return 0U;
    }
    if (pitch != NULL) {
        *pitch = g_dmimu.pitch;
    }
    if (yaw != NULL) {
        *yaw = g_dmimu.yaw;
    }
    if (roll != NULL) {
        *roll = g_dmimu.roll;
    }
    return 1U;
}

/**
 * @brief 读取角速度数据
 * @retval 1=已有有效数据，0=尚未收到角速度回包
 */
uint8_t DMIMU_CAN_GetGyro(float *gx, float *gy, float *gz)
{
    if (g_dmimu.has_gyro == 0U) {
        return 0U;
    }
    if (gx != NULL) {
        *gx = g_dmimu.gyro[0];
    }
    if (gy != NULL) {
        *gy = g_dmimu.gyro[1];
    }
    if (gz != NULL) {
        *gz = g_dmimu.gyro[2];
    }
    return 1U;
}

/**
 * @brief 读取加速度数据
 * @retval 1=已有有效数据，0=尚未收到加速度回包
 */
uint8_t DMIMU_CAN_GetAccel(float *ax, float *ay, float *az)
{
    if (g_dmimu.has_accel == 0U) {
        return 0U;
    }
    if (ax != NULL) {
        *ax = g_dmimu.accel[0];
    }
    if (ay != NULL) {
        *ay = g_dmimu.accel[1];
    }
    if (az != NULL) {
        *az = g_dmimu.accel[2];
    }
    return 1U;
}

/**
 * @brief 直接读取当前缓存的 yaw（航向角）
 * @note  该接口不判断数据新鲜度；建议配合 DMIMU_CAN_IsOnline 使用
 */
float DMIMU_CAN_GetYaw(void)
{
    return g_dmimu.yaw;
}

/**
 * @brief 判断IMU是否在线（最近 timeout_ms 内有回包）
 * @param timeout_ms: 离线判定超时（毫秒）
 * @retval 1=在线，0=离线/未初始化
 */
uint8_t DMIMU_CAN_IsOnline(uint32_t timeout_ms)
{
    if (g_dmimu.online == 0U) {
        return 0U;
    }
    return (HAL_GetTick() - g_dmimu.last_update_ms <= timeout_ms) ? 1U : 0U;
}
