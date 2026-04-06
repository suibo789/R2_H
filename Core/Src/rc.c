#include "rc.h"
#include "usart.h"
#include "dma.h"
#include <stdio.h>
#include <string.h>

/*
 * ============================================================================
 * rc.c 维护说明（ELRS / CRSF 接收与解析）
 * ----------------------------------------------------------------------------
 * 1) 本文件负责：
 *    - 启动 USART2 的 DMA + IDLE 事件接收
 *    - 将“分段到达”的 CRSF 字节流做流式拼包
 *    - 从 CRSF RC 通道帧（type=0x16）解析 10 个通道
 *    - 提供 RC_Receive_ch() 给上层控制任务读取
 *
 * 2) 输入源双保险策略（新增）：
 *    - 网口优先（NET）
 *    - 网口超时后自动回退遥控器（RC）
 *    - NET 与 RC 都超时则进入 SAFE 默认通道
 *
 * 3) 为什么要“流式解析”：
 *    ReceiveToIdle 回调给到的是“本次事件收到的字节数”，不保证天然对齐到协议帧。
 *    也就是说一次回调可能是半帧、1.5帧、或多帧拼接，所以必须：
 *    - 先缓存字节流
 *    - 找帧头
 *    - 按长度字段切帧
 *    - CRC 校验后再解析
 *
 * 4) CRSF 帧结构（常见）：
 *    [0] address
 *    [1] length = type + payload + crc 的总字节数
 *    [2] type
 *    [...] payload
 *    [last] crc8(dvb-s2)
 * ============================================================================
 */

/* 摇杆死区与超时配置 */
#define RC_STICK_DEADBAND 20
#define RC_NET_TIMEOUT_MS 120U
#define RC_TIMEOUT_MS 300U
#define RC_NET_RECOVER_FRAMES 3U

/* CRSF 协议常量 */
#define CRSF_ADDRESS_FLIGHT_CONTROLLER 0xC8U
#define CRSF_ADDRESS_TRANSMITTER       0xEEU
#define CRSF_ADDRESS_RECEIVER          0xECU
#define CRSF_FRAME_TYPE_RC_CHANNELS    0x16U
#define CRSF_RC_FRAME_LEN              0x18U
#define CRSF_LEN_MIN                   2U
#define CRSF_LEN_MAX                   62U

/* 解析器内部字节流缓存长度（不是协议固定长度） */
#define ELRS_STREAM_BUF_SIZE           128U

/* UART2 DMA 双缓冲，HAL 每次回调使用 current_buf_idx 指向的当前缓冲区 */
uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];

/* 上层可读标志：1 表示当前输出通道可用 */
volatile uint8_t remote_data_ready = 0;

/* 当前生效输出通道（上层统一从这组读取） */
static volatile int16_t ch[10] = {0};
static volatile int16_t ch_or[10] = {0};

/* 网口来源通道缓存 */
static volatile int16_t net_ch[10] = {0};
static volatile int16_t net_ch_or[10] = {0};

/* 遥控器来源通道缓存 */
static volatile int16_t rc_ch[10] = {0};
static volatile int16_t rc_ch_or[10] = {0};

/* 输入源仲裁状态 */
static volatile uint8_t rc_net_control_enabled = 0U;
static volatile uint32_t rc_net_last_update_tick = 0U;
static volatile uint32_t rc_last_update_tick = 0U;
static volatile uint8_t rc_net_seen_once = 0U;
static volatile uint8_t rc_seen_once = 0U;
static volatile uint8_t rc_net_recover_count = 0U;
static volatile RC_InputSource_t rc_input_source = RC_INPUT_SOURCE_SAFE;

/* DMA 双缓冲索引：0/1 交替 */
volatile uint8_t current_buf_idx = 0;

/* 调试计数器：用于快速判断“没收到字节”还是“收到但解析失败” */
volatile uint32_t elrs_rx_event_cnt = 0U;
volatile uint32_t elrs_rx_bytes_cnt = 0U;
volatile uint32_t elrs_frame_ok_cnt = 0U;
volatile uint32_t elrs_frame_fail_cnt = 0U;

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

/* 流式拼包缓存及当前有效长度 */
static uint8_t elrs_stream_buf[ELRS_STREAM_BUF_SIZE];
static uint16_t elrs_stream_len = 0U;

/* 兼容不同发送端/模块可能使用的 CRSF 地址 */
static uint8_t CRSF_IsAddressSupported(uint8_t addr)
{
    return (uint8_t)((addr == CRSF_ADDRESS_FLIGHT_CONTROLLER) ||
                     (addr == CRSF_ADDRESS_TRANSMITTER) ||
                     (addr == CRSF_ADDRESS_RECEIVER));
}

/**
 * @brief 摇杆死区处理（仅用于 CH0~CH3）
 * @param value 原始通道值（以 992 为中点偏移后的值）
 * @return 死区内返回 0，死区外返回原值
 */
static int16_t RC_ApplyStickDeadband(int16_t value)
{
    if ((value > -RC_STICK_DEADBAND) && (value < RC_STICK_DEADBAND)) {
        return 0;
    }
    return value;
}

static int16_t RC_ClampS16(int16_t value, int16_t min_v, int16_t max_v)
{
    if (value < min_v) {
        return min_v;
    }
    if (value > max_v) {
        return max_v;
    }
    return value;
}

static int16_t RC_MapSwitch13(int16_t value)
{
    return (value == 3) ? 3 : 1;
}

static int16_t RC_MapSwitch123(int16_t value)
{
    if (value <= 1) {
        return 1;
    }
    if (value >= 3) {
        return 3;
    }
    return 2;
}

/* SAFE 模式默认值：摇杆归零，开关置 1 */
static void RC_SetSafeDefaultChannels(void)
{
    ch_or[0] = 0;
    ch_or[1] = 0;
    ch_or[2] = 0;
    ch_or[3] = 0;

    ch[0] = 0;
    ch[1] = 0;
    ch[2] = 0;
    ch[3] = 0;

    ch[4] = 1;
    ch[5] = 1;
    ch[6] = 1;
    ch[7] = 1;
    ch[8] = 1;
    ch[9] = 1;

    remote_data_ready = 0U;
}

/* 将某一来源通道写入“当前生效输出通道” */
static void RC_CopyActiveChannels(const volatile int16_t *src_ch, const volatile int16_t *src_or)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) {
        ch_or[i] = src_or[i];
    }
    for (i = 0U; i < 10U; i++) {
        ch[i] = src_ch[i];
    }
    remote_data_ready = 1U;
}

/* 切换输入源并刷新当前生效输出通道 */
static void RC_ApplyInputSource(RC_InputSource_t source)
{
    rc_input_source = source;

    if (source == RC_INPUT_SOURCE_NET) {
        RC_CopyActiveChannels(net_ch, net_ch_or);
    } else if (source == RC_INPUT_SOURCE_RC) {
        RC_CopyActiveChannels(rc_ch, rc_ch_or);
    } else {
        RC_SetSafeDefaultChannels();
    }
}

/*
 * 输入源仲裁规则：
 * 1) net_control 关闭：仅 RC 或 SAFE
 * 2) net_control 开启：
 *    - NET 新鲜则优先 NET（并要求连续恢复帧数）
 *    - NET 超时且 RC 新鲜则回退 RC
 *    - 都不新鲜则 SAFE
 */
static void RC_UpdateInputSource(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t net_fresh = 0U;
    uint8_t rc_fresh = 0U;
    RC_InputSource_t new_source = RC_INPUT_SOURCE_SAFE;

    if ((rc_net_control_enabled != 0U) &&
        (rc_net_seen_once != 0U) &&
        ((uint32_t)(now - rc_net_last_update_tick) <= RC_NET_TIMEOUT_MS)) {
        net_fresh = 1U;
    }

    if ((rc_seen_once != 0U) &&
        ((uint32_t)(now - rc_last_update_tick) <= RC_TIMEOUT_MS)) {
        rc_fresh = 1U;
    }

    if (rc_net_control_enabled == 0U) {
        new_source = (rc_fresh != 0U) ? RC_INPUT_SOURCE_RC : RC_INPUT_SOURCE_SAFE;
        rc_net_recover_count = 0U;
    } else if (net_fresh != 0U) {
        if ((rc_input_source == RC_INPUT_SOURCE_NET) ||
            (rc_net_recover_count >= RC_NET_RECOVER_FRAMES)) {
            new_source = RC_INPUT_SOURCE_NET;
        } else if (rc_fresh != 0U) {
            new_source = RC_INPUT_SOURCE_RC;
        } else {
            new_source = RC_INPUT_SOURCE_SAFE;
        }
    } else if (rc_fresh != 0U) {
        new_source = RC_INPUT_SOURCE_RC;
        rc_net_recover_count = 0U;
    } else {
        new_source = RC_INPUT_SOURCE_SAFE;
        rc_net_recover_count = 0U;
    }

    if ((new_source != rc_input_source) || (new_source == RC_INPUT_SOURCE_SAFE)) {
        RC_ApplyInputSource(new_source);
    }
}

/* 对外读通道前统一做一次时效检查/源仲裁 */
static void RC_NetTimeoutCheck(void)
{
    RC_UpdateInputSource();
}

/* 开关网口控制功能（开启后默认进入 SAFE，等待首帧） */
void RC_NetControl_Enable(uint8_t enable)
{
    rc_net_control_enabled = (enable != 0U) ? 1U : 0U;

    if (rc_net_control_enabled != 0U) {
        rc_net_last_update_tick = HAL_GetTick();
        rc_net_seen_once = 0U;
        rc_net_recover_count = 0U;
        RC_ApplyInputSource(RC_INPUT_SOURCE_SAFE);
    } else {
        RC_UpdateInputSource();
    }
}

uint8_t RC_NetControl_IsEnabled(void)
{
    return rc_net_control_enabled;
}

/* 当前输入源查询：SAFE/NET/RC */
RC_InputSource_t RC_GetInputSource(void)
{
    RC_NetTimeoutCheck();
    return rc_input_source;
}

/* 网口数据年龄（ms），若不可用返回 0xFFFFFFFF */
uint32_t RC_GetNetAgeMs(void)
{
    if ((rc_net_control_enabled == 0U) || (rc_net_seen_once == 0U)) {
        return 0xFFFFFFFFU;
    }
    return (uint32_t)(HAL_GetTick() - rc_net_last_update_tick);
}

/* 遥控器数据年龄（ms），若不可用返回 0xFFFFFFFF */
uint32_t RC_GetRcAgeMs(void)
{
    if (rc_seen_once == 0U) {
        return 0xFFFFFFFFU;
    }
    return (uint32_t)(HAL_GetTick() - rc_last_update_tick);
}

/* 接收网口通道并写入 NET 缓冲，再参与仲裁 */
void RC_NetControl_UpdateChannels(const int16_t *channels, uint8_t count)
{
    uint8_t i;

    if ((channels == NULL) || (count < 10U) || (rc_net_control_enabled == 0U)) {
        return;
    }

    for (i = 0U; i < 4U; i++) {
        int16_t stick = RC_ClampS16(channels[i], -992, 992);
        net_ch_or[i] = stick;
        net_ch[i] = RC_ApplyStickDeadband(stick);
    }

    net_ch[4] = RC_MapSwitch13(channels[4]);
    net_ch[5] = RC_MapSwitch123(channels[5]);
    net_ch[6] = RC_MapSwitch123(channels[6]);
    net_ch[7] = RC_MapSwitch13(channels[7]);
    net_ch[8] = RC_MapSwitch13(channels[8]);
    net_ch[9] = RC_MapSwitch13(channels[9]);

    rc_net_seen_once = 1U;
    rc_net_last_update_tick = HAL_GetTick();
    if (rc_net_recover_count < RC_NET_RECOVER_FRAMES) {
        rc_net_recover_count++;
    }

    RC_UpdateInputSource();
    if (rc_input_source == RC_INPUT_SOURCE_NET) {
        RC_CopyActiveChannels(net_ch, net_ch_or);
    }
}

/**
 * @brief CRSF 使用的 CRC8(DVB-S2) 计算
 * @note  多项式 0xD5，初值 0x00
 * @param data 待校验数据
 * @param len  数据长度
 * @return 计算得到的 CRC
 */
static uint8_t CRSF_Crc8DvbS2(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0xD5U);
            } else {
                crc <<= 1U;
            }
        }
    }
    return crc;
}

/**
 * @brief 从流缓存头部消费 size 字节
 * @note  内部使用 memmove 左移保留未消费的数据
 */
static void ELRS_StreamConsume(uint16_t size)
{
    if (size >= elrs_stream_len) {
        elrs_stream_len = 0U;
        return;
    }
    memmove(elrs_stream_buf, &elrs_stream_buf[size], elrs_stream_len - size);
    elrs_stream_len = (uint16_t)(elrs_stream_len - size);
}

/**
 * @brief 向流缓存追加新收到的字节
 * @note
 *  - 如果输入超过缓存容量，只保留最后 ELRS_STREAM_BUF_SIZE 字节
 *  - 如果追加后超限，会丢弃最早的数据（并计一次 fail，用于调试）
 */
static void ELRS_StreamPush(const uint8_t *data, uint16_t size)
{
    if ((data == NULL) || (size == 0U)) {
        return;
    }

    if (size > ELRS_STREAM_BUF_SIZE) {
        data += (size - ELRS_STREAM_BUF_SIZE);
        size = ELRS_STREAM_BUF_SIZE;
    }

    if ((elrs_stream_len + size) > ELRS_STREAM_BUF_SIZE) {
        uint16_t drop = (uint16_t)(elrs_stream_len + size - ELRS_STREAM_BUF_SIZE);
        memmove(elrs_stream_buf, &elrs_stream_buf[drop], elrs_stream_len - drop);
        elrs_stream_len = (uint16_t)(elrs_stream_len - drop);
        elrs_frame_fail_cnt++;
    }

    memcpy(&elrs_stream_buf[elrs_stream_len], data, size);
    elrs_stream_len = (uint16_t)(elrs_stream_len + size);
}

/**
 * @brief 从紧凑 11bit 通道区提取一个通道值
 * @param payload CRSF RC payload 起始地址（14字节）
 * @param start_bit 该通道在 payload 中的起始 bit 位
 * @return 11bit 原始值（0~2047）
 */
static int16_t RC_Parse11Bit(const uint8_t *payload, uint8_t start_bit)
{
    uint8_t byte_index = (uint8_t)(start_bit >> 3U);
    uint8_t bit_offset = (uint8_t)(start_bit & 0x07U);
    uint32_t raw = ((uint32_t)payload[byte_index]) |
                   ((uint32_t)payload[byte_index + 1U] << 8U) |
                   ((uint32_t)payload[byte_index + 2U] << 16U);
    raw >>= bit_offset;
    return (int16_t)(raw & 0x07FFU);
}

/**
 * @brief 启动 ELRS UART2 接收
 * @note 使用 HAL_UARTEx_ReceiveToIdle_DMA，回调由 usart.c 分发到 ELRS_UART2_RxEventHandler()
 */
void ELRS_UART2_Start(void)
{
    current_buf_idx = 0U;
    memset(elrs_rx_buffer, 0, sizeof(elrs_rx_buffer));
    memset(elrs_stream_buf, 0, sizeof(elrs_stream_buf));
    elrs_stream_len = 0U;
    remote_data_ready = 0U;

    elrs_rx_event_cnt = 0U;
    elrs_rx_bytes_cnt = 0U;
    elrs_frame_ok_cnt = 0U;
    elrs_frame_fail_cnt = 0U;

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
    }

    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

/**
 * @brief USART2 的 ReceiveToIdle 回调处理函数（由 usart.c 调用）
 * @param size 本次事件接收到的字节数
 *
 * 流式解析步骤：
 * 1) 把当前 DMA 缓冲区这段字节 append 到 stream buffer
 * 2) 循环尝试切帧（找帧头、按长度、CRC 校验）
 * 3) 仅当 type=0x16 且 length=0x18 才交给 ELRSDataProcess()
 * 4) 切换 DMA 双缓冲并重启下一次接收
 */
void ELRS_UART2_RxEventHandler(uint16_t size)
{
    elrs_rx_event_cnt++;

    if ((size > 0U) && (size <= ELRS_FRAME_LENGTH)) {
        elrs_rx_bytes_cnt += size;
        ELRS_StreamPush(elrs_rx_buffer[current_buf_idx], size);

        while (elrs_stream_len >= 3U) {
            uint16_t head = 0U;
            while ((head < elrs_stream_len) &&
                   (!CRSF_IsAddressSupported(elrs_stream_buf[head]))) {
                head++;
            }
            if (head > 0U) {
                ELRS_StreamConsume(head);
                continue;
            }

            if (elrs_stream_len < 3U) {
                break;
            }

            uint8_t frame_len = elrs_stream_buf[1];
            if ((frame_len < CRSF_LEN_MIN) || (frame_len > CRSF_LEN_MAX)) {
                ELRS_StreamConsume(1U);
                elrs_frame_fail_cnt++;
                continue;
            }

            /* total_len = address(1) + length(1) + frame_len */
            uint16_t total_len = (uint16_t)(frame_len + 2U);
            if (elrs_stream_len < total_len) {
                break;
            }

            uint8_t calc_crc = CRSF_Crc8DvbS2(&elrs_stream_buf[2], (uint8_t)(frame_len - 1U));
            uint8_t recv_crc = elrs_stream_buf[total_len - 1U];
            if (calc_crc != recv_crc) {
                ELRS_StreamConsume(1U);
                elrs_frame_fail_cnt++;
                continue;
            }

            if ((frame_len == CRSF_RC_FRAME_LEN) &&
                (elrs_stream_buf[2] == CRSF_FRAME_TYPE_RC_CHANNELS)) {
                ELRSDataProcess(elrs_stream_buf);
            }

            ELRS_StreamConsume(total_len);
        }
    }

    current_buf_idx ^= 1U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
        return;
    }

    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

/**
 * @brief 解析一帧“已经校验通过”的 RC 通道帧
 * @param rdata 指向整帧起始（address）
 *
 * 通道处理约定：
 * - CH0~CH3：减去 992 后作为摇杆量，再做死区
 * - CH4~CH9：按遥控器开关档位映射到 1/2/3
 *
 * 说明：本函数只更新 RC 缓冲，不直接覆盖 NET 缓冲。
 */
void ELRSDataProcess(const uint8_t *rdata)
{
    if ((rdata == NULL) ||
        (!CRSF_IsAddressSupported(rdata[0])) ||
        (rdata[1] != CRSF_RC_FRAME_LEN) ||
        (rdata[2] != CRSF_FRAME_TYPE_RC_CHANNELS)) {
        elrs_frame_fail_cnt++;
        return;
    }

    const uint8_t *payload = &rdata[3];

    rc_ch[0] = RC_Parse11Bit(payload, 0U);
    rc_ch[1] = RC_Parse11Bit(payload, 11U);
    rc_ch[2] = RC_Parse11Bit(payload, 22U);
    rc_ch[3] = RC_Parse11Bit(payload, 33U);
    rc_ch[4] = RC_Parse11Bit(payload, 44U);
    rc_ch[5] = RC_Parse11Bit(payload, 55U);
    rc_ch[6] = RC_Parse11Bit(payload, 66U);
    rc_ch[7] = RC_Parse11Bit(payload, 77U);
    rc_ch[8] = RC_Parse11Bit(payload, 88U);
    rc_ch[9] = RC_Parse11Bit(payload, 99U);

    rc_ch[0] = (int16_t)(rc_ch[0] - 992);
    rc_ch[1] = (int16_t)(rc_ch[1] - 992);
    rc_ch[2] = (int16_t)(rc_ch[2] - 992);
    rc_ch[3] = (int16_t)(rc_ch[3] - 992);
    rc_ch_or[0] = rc_ch[0];
    rc_ch_or[1] = rc_ch[1];
    rc_ch_or[2] = rc_ch[2];
    rc_ch_or[3] = rc_ch[3];

    rc_ch[0] = RC_ApplyStickDeadband(rc_ch[0]);
    rc_ch[1] = RC_ApplyStickDeadband(rc_ch[1]);
    rc_ch[2] = RC_ApplyStickDeadband(rc_ch[2]);
    rc_ch[3] = RC_ApplyStickDeadband(rc_ch[3]);

    if (rc_ch[4] == 191) {
        rc_ch[4] = 1;
    } else if (rc_ch[4] == 1792) {
        rc_ch[4] = 3;
    }

    if (rc_ch[5] == 191) {
        rc_ch[5] = 1;
    } else if (rc_ch[5] == 997) {
        rc_ch[5] = 2;
    } else if (rc_ch[5] == 1792) {
        rc_ch[5] = 3;
    }

    if (rc_ch[6] == 191) {
        rc_ch[6] = 1;
    } else if (rc_ch[6] == 997) {
        rc_ch[6] = 2;
    } else if (rc_ch[6] == 1792) {
        rc_ch[6] = 3;
    }

    if (rc_ch[7] == 191) {
        rc_ch[7] = 1;
    } else if (rc_ch[7] == 1792) {
        rc_ch[7] = 3;
    }

    if (rc_ch[8] == 191) {
        rc_ch[8] = 1;
    } else if (rc_ch[8] == 1792) {
        rc_ch[8] = 3;
    }

    if (rc_ch[9] == 191) {
        rc_ch[9] = 1;
    } else if (rc_ch[9] == 1792) {
        rc_ch[9] = 3;
    }

    rc_seen_once = 1U;
    rc_last_update_tick = HAL_GetTick();
    RC_UpdateInputSource();
    if (rc_input_source == RC_INPUT_SOURCE_RC) {
        RC_CopyActiveChannels(rc_ch, rc_ch_or);
    }

    elrs_frame_ok_cnt++;
}

/* 读取当前生效通道（先执行一次仲裁与超时检查） */
int16_t RC_Receive_ch(uint8_t num)
{
    RC_NetTimeoutCheck();

    if (num > 9U)
    {
        return 0;
    }

    return ch[num];
}

/* 读取原始摇杆值（CH0~CH3）或当前生效值（CH4~CH9） */
int16_t RC_Receive_ORch(uint8_t num)
{
    RC_NetTimeoutCheck();

    if (num > 9U)
    {
        return 0;
    }

    if (num <= 3U)
    {
        return ch_or[num];
    }

    return ch[num];
}
