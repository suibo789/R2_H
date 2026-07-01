#include "comm_can.h"
#include "can.h"
#include "string.h"
#include "stdio.h"

#define CAN_POINTER_COMM        (&hcan2)
#define LIMIT_MIN_MAX(x,min,max) (x) = (((x) <= (min)) ? (min) : (((x) >= (max)) ? (max) : (x)))

#define POS_MAX_Default         95.5f
#define VEL_MAX_DEFAULT         45.0f
#define T_MAX_DEFAULT           18.0f
#define KP_MAX                  500.0f
#define KD_MAX                  5.0f
#define POSITION_COUNTS_PER_REV 16384.0f
#define DEGREES_PER_REV         360.0f
#define COMM_CAN_TX_TIMEOUT_MS  1U
#define COMM_CAN_DEFAULT_RX_ID  0x04U
#define COMM_CAN_REPLY_ID_FLAG  0x100U

float pos_max = POS_MAX_Default;
float vel_max = VEL_MAX_DEFAULT;
float t_max = T_MAX_DEFAULT;

_CAN_Para_t MOTOR4305_CANBACK_DATA;
CanRxMessage_t CanRxMessage;
uint8_t canTxBuf[8] = {0};

static uint16_t s_comm_can_rx_dev_id = COMM_CAN_DEFAULT_RX_ID;
static volatile uint32_t s_comm_can_position_rx_count = 0U;

static void _Transmit(CAN_HandleTypeDef *canHandle,
                      uint16_t dev_id,
                      uint8_t cmd_id,
                      uint8_t data_size,
                      uint8_t *data);
static uint8_t _WaitTxMailboxFree(CAN_HandleTypeDef *canHandle);

int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    return (int)((LIMIT_MIN_MAX(x, x_min, x_max) - offset) *
                 ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void CommCan_Init(void)
{
    CAN_FilterTypeDef sCAN_Filter;
    HAL_CAN_StateTypeDef state;

    sCAN_Filter.FilterBank = 14;
    sCAN_Filter.FilterMode = CAN_FILTERMODE_IDMASK;
    sCAN_Filter.FilterScale = CAN_FILTERSCALE_16BIT;
    sCAN_Filter.FilterIdHigh = 0;
    sCAN_Filter.FilterIdLow = 0;
    sCAN_Filter.FilterMaskIdHigh = 0;
    sCAN_Filter.FilterMaskIdLow = 0;
    sCAN_Filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    sCAN_Filter.FilterActivation = ENABLE;
    sCAN_Filter.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(CAN_POINTER_COMM, &sCAN_Filter);
    state = HAL_CAN_GetState(CAN_POINTER_COMM);
    if (state == HAL_CAN_STATE_READY) {
        HAL_CAN_Start(CAN_POINTER_COMM);
    }
    HAL_CAN_ActivateNotification(CAN_POINTER_COMM, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void CommCan_SetRxDeviceId(uint16_t dev_addr)
{
    s_comm_can_rx_dev_id = (uint16_t)(dev_addr & 0x07FFU);
}

static uint8_t _WaitTxMailboxFree(CAN_HandleTypeDef *canHandle)
{
    uint32_t start_tick = HAL_GetTick();

    while ((HAL_CAN_GetTxMailboxesFreeLevel(canHandle) == 0U) &&
           ((uint32_t)(HAL_GetTick() - start_tick) < COMM_CAN_TX_TIMEOUT_MS)) {
    }

    return (HAL_CAN_GetTxMailboxesFreeLevel(canHandle) != 0U);
}

static void _Transmit(CAN_HandleTypeDef *canHandle, uint16_t dev_id, uint8_t cmd_id, uint8_t data_size, uint8_t *data)
{
    CAN_TxHeaderTypeDef CAN_Header;
    uint32_t canTxMailbox;
    uint8_t i = 0;

    if (data_size <= 7)
    {
        canTxBuf[0] = cmd_id;

        if (data_size != 0)
        {
            if (data != NULL)
            {
                for (i = 0; i < data_size; i++)
                {
                    canTxBuf[i + 1] = data[i];
                }
            }
            else
            {
                return;
            }
        }

        CAN_Header.StdId = dev_id;
        CAN_Header.IDE = CAN_ID_STD;
        CAN_Header.RTR = CAN_RTR_DATA;
        CAN_Header.DLC = (data_size + 1);
        CAN_Header.TransmitGlobalTime = DISABLE;

        if (_WaitTxMailboxFree(canHandle) == 0U) {
            return;
        }

        (void)HAL_CAN_AddTxMessage(canHandle, &CAN_Header, canTxBuf, &canTxMailbox);
    }
}

void CommCan_SysMotorRestart(uint16_t dev_addr)
{
    uint8_t tmp_buf[7];
    tmp_buf[0] = 0xFF;
    tmp_buf[1] = 0x00;
    tmp_buf[2] = 0xFF;
    tmp_buf[3] = 0x00;
    tmp_buf[4] = 0xFF;
    tmp_buf[5] = 0x00;
    tmp_buf[6] = 0xFF;
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_Restart, 7, tmp_buf);
}

void CommCan_GetVerInfo(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetVerInfo, 0, NULL);
}

void CommCan_GetIq(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetIq, 0, NULL);
}

void CommCan_GetVelocity(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetVelocity, 0, NULL);
}

void CommCan_GetPosition(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetPosition, 0, NULL);
}

void CommCan_GetStatusInfo(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetStatusInfo, 0, NULL);
}

void CommCan_GetMotorPara(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetMotorPara, 0, NULL);
}

void CommCan_CAN_GetRunStatus(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetRunStatus, 0, NULL);
}

void CommCan_SysMotorResetFault(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_ResetFault, 0, NULL);
}

/*
 * 设置当前位置为零点。
 * dev_addr 为 CAN 标准帧设备 ID。
 * 该函数只发送零点写入命令，不会让电机转动。
 */
void CommCan_SetZeroByCurrentRawAngle(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetZeroByCurrentRawAngle, 0, NULL);
}

void CommCan_SetPosCtrlMaxVelocity(uint16_t dev_addr, float target_param)
{
    uint32_t target_val = (uint32_t)(target_param * 100);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetPosCtrlMaxVelocity, 4, (uint8_t *)&target_val);
}

void CommCan_SetPosVelCtrlMaxIq(uint16_t dev_addr, float target_param)
{
    uint32_t target_val = (uint32_t)(target_param * 1000);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetPosVelCtrlMaxIq, 4, (uint8_t *)&target_val);
}

void CommCan_SetIqCtrlSlope(uint16_t dev_addr, float target_param)
{
    uint32_t target_val = (uint32_t)(target_param * 1000);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetIqCtrlSlope, 4, (uint8_t *)&target_val);
}

void CommCan_SetVelCtrlAcc(uint16_t dev_addr, float target_param)
{
    uint32_t target_val = (uint32_t)(target_param * 100);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetVelCtrlAcc, 4, (uint8_t *)&target_val);
}

void CommCan_SetPosKpParam(uint16_t dev_addr, float target_param)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_Pos_Kp, 4, (uint8_t *)&target_param);
}

void CommCan_SetPosKiParam(uint16_t dev_addr, float target_param)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_Pos_Ki, 4, (uint8_t *)&target_param);
}

void CommCan_SetVelKpParam(uint16_t dev_addr, float target_param)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_Vel_Kp, 4, (uint8_t *)&target_param);
}

void CommCan_SetVelKiParam(uint16_t dev_addr, float target_param)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_Vel_Ki, 4, (uint8_t *)&target_param);
}

void CommCan_SetIq(uint16_t dev_addr, float target_Iq)
{
    int32_t tmp_val = (int32_t)(target_Iq * 1000);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetIqCtrlTragetVal, 4, (uint8_t *)&tmp_val);
}

void CommCan_SetVelocity(uint16_t dev_addr, float target_vel)
{
    int32_t tmp_val = (int32_t)(target_vel * 100);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetVelCtrlTragetVal, 4, (uint8_t *)&tmp_val);
}

void CommCan_SetAbsPosition_Count(uint16_t dev_addr, int32_t target_pos)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetAbsPosCtrlTragetVal, 4, (uint8_t *)&target_pos);
}

int32_t CommCan_DegreeToPositionCount(float target_deg)
{
    float target_count_f = target_deg * (POSITION_COUNTS_PER_REV / DEGREES_PER_REV);

    return (target_count_f >= 0.0f) ?
           (int32_t)(target_count_f + 0.5f) :
           (int32_t)(target_count_f - 0.5f);
}

float CommCan_PositionCountToDegree(int32_t target_count)
{
    return ((float)target_count) * (DEGREES_PER_REV / POSITION_COUNTS_PER_REV);
}

uint32_t CommCan_GetPositionRxCount(void)
{
    return s_comm_can_position_rx_count;
}

uint8_t CommCan_GetCachedPosition_Degree(float *position_deg)
{
    if (position_deg == NULL) {
        return 0U;
    }

    *position_deg = CommCan_PositionCountToDegree(
        MOTOR4305_CANBACK_DATA.CAN_GetPosition.MultiAbsPosCtrlTragetVal
    );

    return (s_comm_can_position_rx_count != 0U) ? 1U : 0U;
}

/*
 * 角度相对位置控制。
 * target_deg 单位为度，可正可负；0 度表示当前位置保持。
 * max_speed_rpm 单位为 rpm，负数会自动取绝对值。
 * 内部换算：360 度 = 16384 Counts，然后先设置最大速度，再用 0xC3 下发相对位置。
 */
void CommCan_SetAbsPosition_Degree(uint16_t dev_addr, float target_deg, float max_speed_rpm)
{
    float speed_rpm = (max_speed_rpm >= 0.0f) ? max_speed_rpm : -max_speed_rpm;
    int32_t target_count = CommCan_DegreeToPositionCount(target_deg);

    CommCan_SetPosCtrlMaxVelocity(dev_addr, speed_rpm);
    CommCan_SetRelateive_Count(dev_addr, target_count);
}

void CommCan_SetAbsPositionTarget_Degree(uint16_t dev_addr, float target_deg, float max_speed_rpm)
{
    float speed_rpm = (max_speed_rpm >= 0.0f) ? max_speed_rpm : -max_speed_rpm;
    int32_t target_count = CommCan_DegreeToPositionCount(target_deg);

    CommCan_SetPosCtrlMaxVelocity(dev_addr, speed_rpm);
    CommCan_SetAbsPosition_Count(dev_addr, target_count);
}

void CommCan_SetRelateive_Count(uint16_t dev_addr, int32_t target_pos)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_SetRelateiveTragetVal, 4, (uint8_t *)&target_pos);
}

void CommCan_ShortestHomePosition(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_ShortestHomePosition, 0, NULL);
}

void CommCan_BreakCtrl(uint16_t dev_addr, uint8_t open_or_close)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_BreakCtrl, 1, &open_or_close);
}

void CommCan_MotorDisableCtrl(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_DisableCtrl, 0, NULL);
}

void CommCan_GetMitCtrlModePara(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetConfigMitCtrlModePara, 0, NULL);
}

void CommCan_ConfigMitCtrlModePara(uint16_t dev_addr, float pos_max_config, float vel_max_config, float t_max_config)
{
    uint16_t config_data[3];
    config_data[0] = (uint16_t)(pos_max_config * 10);
    config_data[1] = (uint16_t)(vel_max_config * 100);
    config_data[2] = (uint16_t)(t_max_config * 100);
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetConfigMitCtrlModePara, 6, (uint8_t *)&config_data);
}

void CommCan_GetMitCtrlModeRealTimeData(uint16_t dev_addr)
{
    _Transmit(CAN_POINTER_COMM, dev_addr, eCAN_GetMitCtrlModeRealTimeData, 0, NULL);
}

void CommCan_MotorRunCtrlMode_Control(uint32_t dev_addr,
                                      float pos_target,
                                      float vel_target,
                                      float pos_gain_kp,
                                      float vel_gain_kd,
                                      float torque_target)
{
    uint8_t tmp_buf[8];
    CAN_TxHeaderTypeDef CAN_Header;
    uint32_t canTxMailbox;
    uint16_t position = (uint16_t)float_to_uint(pos_target, -pos_max, pos_max, 16);
    uint16_t velocity = (uint16_t)float_to_uint(vel_target, -vel_max, vel_max, 12);
    uint16_t kp = (uint16_t)float_to_uint(pos_gain_kp, 0, KP_MAX, 12);
    uint16_t kd = (uint16_t)float_to_uint(vel_gain_kd, 0, KD_MAX, 12);
    uint16_t torque = (uint16_t)float_to_uint(torque_target, -t_max, t_max, 12);

    tmp_buf[0] = (uint8_t)(position >> 8);
    tmp_buf[1] = (uint8_t)(position & 0xFF);
    tmp_buf[2] = (uint8_t)(velocity >> 4);
    tmp_buf[3] = (uint8_t)(((velocity & 0x0F) << 4) | (kp >> 8));
    tmp_buf[4] = (uint8_t)(kp & 0xFF);
    tmp_buf[5] = (uint8_t)(kd >> 4);
    tmp_buf[6] = (uint8_t)(((kd & 0x0F) << 4) | (torque >> 8));
    tmp_buf[7] = (uint8_t)(torque & 0xFF);

    CAN_Header.StdId = 0x400 | dev_addr;
    CAN_Header.IDE = CAN_ID_STD;
    CAN_Header.RTR = CAN_RTR_DATA;
    CAN_Header.DLC = sizeof(tmp_buf);
    CAN_Header.TransmitGlobalTime = DISABLE;

    if (_WaitTxMailboxFree(CAN_POINTER_COMM) == 0U) {
        return;
    }

    (void)HAL_CAN_AddTxMessage(CAN_POINTER_COMM, &CAN_Header, tmp_buf, &canTxMailbox);
}

void CommCan_ParseRxFrame(CAN_HandleTypeDef *canHandle,
                          const CAN_RxHeaderTypeDef *rxHeader,
                          const uint8_t rxData[8])
{
    uint8_t rx_cmd = 0;
    uint16_t rx_dev_id;
    uint16_t rx_reply_id;

    if ((canHandle != CAN_POINTER_COMM) || (rxHeader == NULL) || (rxData == NULL)) {
        return;
    }

    rx_dev_id = s_comm_can_rx_dev_id;
    rx_reply_id = (uint16_t)(COMM_CAN_REPLY_ID_FLAG | rx_dev_id);

    if ((rxHeader->StdId != rx_dev_id) &&
        (rxHeader->StdId != rx_reply_id)) {
        return;
    }

    CanRxMessage.RxHead = *rxHeader;
    memcpy(CanRxMessage.canRxBuf, rxData, sizeof(CanRxMessage.canRxBuf));
    rx_cmd = CanRxMessage.canRxBuf[0];

    switch (rx_cmd)
    {
        case eCAN_GetVerInfo:
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.BootAppStatus, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.BootAppStatus));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.ApplicationStatus, &(CanRxMessage.canRxBuf[3]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.ApplicationStatus));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.HardwardStatus, &(CanRxMessage.canRxBuf[5]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.HardwardStatus));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.CAN_SelfStatues, &(CanRxMessage.canRxBuf[7]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetVerInfo.CAN_SelfStatues));
            break;

        case eCAN_Pos_Kp:
            memcpy(&MOTOR4305_CANBACK_DATA.Pos_kp_param, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.Pos_kp_param));
            break;

        case eCAN_Pos_Ki:
            memcpy(&MOTOR4305_CANBACK_DATA.Pos_ki_param, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.Pos_ki_param));
            break;

        case eCAN_Vel_Kp:
            memcpy(&MOTOR4305_CANBACK_DATA.Vel_kp_param, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.Vel_kp_param));
            break;

        case eCAN_Vel_Ki:
            memcpy(&MOTOR4305_CANBACK_DATA.Vel_ki_param, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.Vel_ki_param));
            break;

        case eCAN_SetIqCtrlTragetVal:
        case eCAN_GetIq:
            memcpy(&MOTOR4305_CANBACK_DATA.IqCurrentValue, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.IqCurrentValue));
            break;

        case eCAN_SetVelCtrlTragetVal:
        case eCAN_GetVelocity:
            memcpy(&MOTOR4305_CANBACK_DATA.RealtimeVelocity, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.RealtimeVelocity));
            break;

        case eCAN_DisableCtrl:
        case eCAN_GetStatusInfo:
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.BusVoltage_multi100, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.BusVoltage_multi100));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.BusCurrent_multi100, &(CanRxMessage.canRxBuf[3]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.BusCurrent_multi100));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.Temperature, &(CanRxMessage.canRxBuf[5]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.Temperature));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.RunMode, &(CanRxMessage.canRxBuf[6]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.RunMode));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.SysFault, &(CanRxMessage.canRxBuf[7]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetStatusInfo.SysFault));
            break;

        case eCAN_ResetFault:
            memcpy(&MOTOR4305_CANBACK_DATA.SysFault, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.SysFault));
            break;

        case eCAN_GetMotorPara:
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.motor_pole, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.motor_pole));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.moment_constant, &(CanRxMessage.canRxBuf[2]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.moment_constant));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.reduction_ratio, &(CanRxMessage.canRxBuf[6]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetMotorPara.reduction_ratio));
            break;

        case eCAN_SetZeroByCurrentRawAngle:
            memcpy(&MOTOR4305_CANBACK_DATA.offset_angle, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.offset_angle));
            break;

        case eCAN_SetPosCtrlMaxVelocity:
            memcpy(&MOTOR4305_CANBACK_DATA.pos_outlimit, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.pos_outlimit));
            break;

        case eCAN_SetPosVelCtrlMaxIq:
            memcpy(&MOTOR4305_CANBACK_DATA.pos_vel_maxiq, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.pos_vel_maxiq));
            break;

        case eCAN_SetIqCtrlSlope:
            memcpy(&MOTOR4305_CANBACK_DATA.iqslope, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.iqslope));
            break;

        case eCAN_SetVelCtrlAcc:
            memcpy(&MOTOR4305_CANBACK_DATA.vel_acc, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.vel_acc));
            break;

        case eCAN_BreakCtrl:
            MOTOR4305_CANBACK_DATA.break_status = CanRxMessage.canRxBuf[1];
            break;

        case eCAN_GetPosition:
        case eCAN_SetAbsPosCtrlTragetVal:
        case eCAN_SetRelateiveTragetVal:
        case eCAN_ShortestHomePosition:
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetPosition.SingleAbsPosCtrlTragetVal, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetPosition.SingleAbsPosCtrlTragetVal));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetPosition.MultiAbsPosCtrlTragetVal, &(CanRxMessage.canRxBuf[3]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetPosition.MultiAbsPosCtrlTragetVal));
            s_comm_can_position_rx_count++;
            break;

        case eCAN_GetConfigMitCtrlModePara:
            memcpy(&MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.pos_max_get, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.pos_max_get));
            memcpy(&MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.vel_max_get, &(CanRxMessage.canRxBuf[3]), sizeof(MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.vel_max_get));
            memcpy(&MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.t_max_get, &(CanRxMessage.canRxBuf[5]), sizeof(MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.t_max_get));
            pos_max = MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.pos_max_get * 0.1f;
            vel_max = MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.vel_max_get * 0.01f;
            t_max = MOTOR4305_CANBACK_DATA.eCAN_GetConfigMitCtrlModePara.t_max_get * 0.01f;
            break;

        case eCAN_GetMitCtrlModeRealTimeData:
        {
            uint8_t *pBuf = CanRxMessage.canRxBuf;
            MOTOR4305_CANBACK_DATA.eCAN_GetCurrentValue.curr_Pos = uint_to_float(((pBuf[1] << 8) | pBuf[2]), -pos_max, pos_max, 16);
            MOTOR4305_CANBACK_DATA.eCAN_GetCurrentValue.curr_vel = uint_to_float(((pBuf[3] << 4) | ((pBuf[4] & 0xF0) >> 4)), -vel_max, vel_max, 12);
            MOTOR4305_CANBACK_DATA.eCAN_GetCurrentValue.curr_torque = uint_to_float((((pBuf[4] & 0x0F) << 8) | pBuf[5]), -t_max, t_max, 12);
            MOTOR4305_CANBACK_DATA.eCAN_GetCurrentValue.status = pBuf[6];
            break;
        }

        case eCAN_GetRunStatus:
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.Temperature, &(CanRxMessage.canRxBuf[1]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.Temperature));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.IqCurrentValue, &(CanRxMessage.canRxBuf[2]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.IqCurrentValue));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.RealtimeVelocity, &(CanRxMessage.canRxBuf[4]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.RealtimeVelocity));
            memcpy(&MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.SingleAbsPosCtrlTragetVal, &(CanRxMessage.canRxBuf[6]), sizeof(MOTOR4305_CANBACK_DATA.CAN_GetRunStatus.SingleAbsPosCtrlTragetVal));
            break;

        default:
            break;
    }
}
