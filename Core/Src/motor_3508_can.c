#include "motor_3508.h"
#include "string.h"
#include "main.h"
#include <stdio.h>
#include <can.h>
#include "cmsis_os.h"

// 全局变量定义
Motor3508_GroupTypeDef motor3508_group = {0};  // 初始化电机集合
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
		osDelay(2);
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
		osDelay(2);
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
