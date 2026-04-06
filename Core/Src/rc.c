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
 * 2) 为什么要“流式解析”：
 *    ReceiveToIdle 回调给到的是“本次事件收到的字节数”，不保证天然对齐到协议帧。
 *    也就是说一次回调可能是半帧、1.5帧、或多帧拼接，所以必须：
 *    - 先缓存字节流
 *    - 找帧头
 *    - 按长度字段切帧
 *    - CRC 校验后再解析
 *
 * 3) CRSF 帧结构（常见）：
 *    [0] address
 *    [1] length = type + payload + crc 的总字节数
 *    [2] type
 *    [...] payload
 *    [last] crc8(dvb-s2)
 * ============================================================================
 */

/* 摇杆死区：仅对 CH0~CH3 生效，小幅抖动直接归零 */
#define RC_STICK_DEADBAND 20
#define RC_NET_TIMEOUT_MS 120U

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

/* 上层可读标志：1 表示最近一次 RC 帧解析成功 */
volatile uint8_t remote_data_ready = 0;

/* 10 个通道缓存：CH0~CH9 */
static volatile int16_t ch[10] = {0};
static volatile int16_t ch_or[10] = {0};
static volatile uint8_t rc_net_control_enabled = 0U;
static volatile uint32_t rc_net_last_update_tick = 0U;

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

static void RC_NetTimeoutCheck(void)
{
    if (rc_net_control_enabled == 0U) {
        return;
    }

    if ((uint32_t)(HAL_GetTick() - rc_net_last_update_tick) > RC_NET_TIMEOUT_MS) {
        RC_SetSafeDefaultChannels();
    }
}

void RC_NetControl_Enable(uint8_t enable)
{
    rc_net_control_enabled = (enable != 0U) ? 1U : 0U;
    if (rc_net_control_enabled != 0U) {
        RC_SetSafeDefaultChannels();
        rc_net_last_update_tick = HAL_GetTick();
    }
}

uint8_t RC_NetControl_IsEnabled(void)
{
    return rc_net_control_enabled;
}

void RC_NetControl_UpdateChannels(const int16_t *channels, uint8_t count)
{
    uint8_t i;

    if ((channels == NULL) || (count < 10U) || (rc_net_control_enabled == 0U)) {
        return;
    }

    for (i = 0U; i < 4U; i++) {
        int16_t stick = RC_ClampS16(channels[i], -992, 992);
        ch_or[i] = stick;
        ch[i] = RC_ApplyStickDeadband(stick);
    }

    ch[4] = RC_MapSwitch13(channels[4]);
    ch[5] = RC_MapSwitch123(channels[5]);
    ch[6] = RC_MapSwitch123(channels[6]);
    ch[7] = RC_MapSwitch13(channels[7]);
    ch[8] = RC_MapSwitch13(channels[8]);
    ch[9] = RC_MapSwitch13(channels[9]);

    remote_data_ready = 1U;
    rc_net_last_update_tick = HAL_GetTick();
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
    /* 接收状态复位 */
    current_buf_idx = 0U;
    memset(elrs_rx_buffer, 0, sizeof(elrs_rx_buffer));
    memset(elrs_stream_buf, 0, sizeof(elrs_stream_buf));
    elrs_stream_len = 0U;
    remote_data_ready = 0U;

    /* 统计清零 */
    elrs_rx_event_cnt = 0U;
    elrs_rx_bytes_cnt = 0U;
    elrs_frame_ok_cnt = 0U;
    elrs_frame_fail_cnt = 0U;

    /* 启动首次 DMA 接收 */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
    }

    /* 关闭 HT（半传输）中断，避免中途打断造成频繁碎片事件 */
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

/**
 * @brief USART2 的 ReceiveToIdle 回调处理函数（由 usart.c 调用）
 * @param size 本次事件接收到的字节数
 *
 * 流式解析步骤：
 * 1) 把当前 DMA 缓冲区这段字节 append 到 stream buffer
 * 2) 循环尝试切帧：
 *    - 找 address(0xC8) 作为同步点
 *    - 读取 length 并做区间校验
 *    - 判断完整帧是否到齐（不齐就等待下次事件）
 *    - 做 CRC 校验，失败则丢 1 字节重同步
 *    - 仅当 type=0x16 且 length=0x18 才交给 ELRSDataProcess()
 * 3) 切换 DMA 双缓冲并重启下一次接收
 */
void ELRS_UART2_RxEventHandler(uint16_t size)
{
    elrs_rx_event_cnt++;

    /* 先处理本次拿到的数据片段 */
    if ((size > 0U) && (size <= ELRS_FRAME_LENGTH)) {
        elrs_rx_bytes_cnt += size;
        ELRS_StreamPush(elrs_rx_buffer[current_buf_idx], size);

        /* 只要流缓存里还有机会形成完整帧，就持续解析 */
        while (elrs_stream_len >= 3U) {
            /* A. 重同步：丢弃帧头前的垃圾字节，直到遇到受支持的 CRSF 地址 */
            uint16_t head = 0U;
            while ((head < elrs_stream_len) &&
                   (!CRSF_IsAddressSupported(elrs_stream_buf[head]))) {
                head++;
            }
            if (head > 0U) {
                ELRS_StreamConsume(head);
                continue;
            }

            /* 至少需要 address + length + type 三个字节 */
            if (elrs_stream_len < 3U) {
                break;
            }

            /* B. 校验 length 合法性 */
            uint8_t frame_len = elrs_stream_buf[1];
            if ((frame_len < CRSF_LEN_MIN) || (frame_len > CRSF_LEN_MAX)) {
                /* length 异常：丢 1 字节重同步 */
                ELRS_StreamConsume(1U);
                elrs_frame_fail_cnt++;
                continue;
            }

            /* total_len = address(1) + length(1) + frame_len */
            uint16_t total_len = (uint16_t)(frame_len + 2U);
            if (elrs_stream_len < total_len) {
                /* 帧还没收全，等下一次回调继续拼 */
                break;
            }

            /* C. CRC 校验：覆盖 type + payload（长度为 frame_len-1），末尾 1 字节是接收 CRC */
            uint8_t calc_crc = CRSF_Crc8DvbS2(&elrs_stream_buf[2], (uint8_t)(frame_len - 1U));
            uint8_t recv_crc = elrs_stream_buf[total_len - 1U];
            if (calc_crc != recv_crc) {
                /* CRC 错：丢 1 字节继续找下一潜在帧头 */
                ELRS_StreamConsume(1U);
                elrs_frame_fail_cnt++;
                continue;
            }

            /*
             * D. 过滤到 RC 通道帧：
             *    - frame_len=0x18（type + 22字节 + crc）
             *    - type=0x16（RC channels packed）
             * 其他类型（如链路统计等）直接忽略但视为“合法已消费”。
             */
            if ((frame_len == CRSF_RC_FRAME_LEN) &&
                (elrs_stream_buf[2] == CRSF_FRAME_TYPE_RC_CHANNELS)) {
                ELRSDataProcess(elrs_stream_buf);
            }

            /* E. 消费这一整帧，继续尝试解析后续拼在一起的帧 */
            ELRS_StreamConsume(total_len);
        }
    }

    /* 切换到另一个 DMA 缓冲区，准备接收下一段数据 */
    current_buf_idx ^= 1U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
        return;
    }

    /* 继续关闭 HT，保持事件来源单一 */
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

/**
 * @brief 解析一帧“已经校验通过”的 RC 通道帧
 * @param rdata 指向整帧起始（address）
 *
 * 通道处理约定：
 * - CH0~CH3：减去 992 后作为摇杆量，再做死区
 * - CH4~CH9：按你当前遥控器开关标定值做离散映射
 *   （191/997/1792 来自你的发射机端开关实际输出）
 */
void ELRSDataProcess(const uint8_t *rdata)
{
    if (rc_net_control_enabled != 0U) {
        return;
    }

    /* 再做一次帧头/类型保护，防御误调用 */
    if ((rdata == NULL) ||
        (!CRSF_IsAddressSupported(rdata[0])) ||
        (rdata[1] != CRSF_RC_FRAME_LEN) ||
        (rdata[2] != CRSF_FRAME_TYPE_RC_CHANNELS)) {
        remote_data_ready = 0U;
        elrs_frame_fail_cnt++;
        return;
    }

    /* payload 从 rdata[3] 开始（rdata[0]=addr, [1]=len, [2]=type） */
    const uint8_t *payload = &rdata[3];

    /* 10 路通道按 11bit 紧凑打包顺序提取 */
    ch[0] = RC_Parse11Bit(payload, 0U);
    ch[1] = RC_Parse11Bit(payload, 11U);
    ch[2] = RC_Parse11Bit(payload, 22U);
    ch[3] = RC_Parse11Bit(payload, 33U);
    ch[4] = RC_Parse11Bit(payload, 44U);
    ch[5] = RC_Parse11Bit(payload, 55U);
    ch[6] = RC_Parse11Bit(payload, 66U);
    ch[7] = RC_Parse11Bit(payload, 77U);
    ch[8] = RC_Parse11Bit(payload, 88U);
    ch[9] = RC_Parse11Bit(payload, 99U);

    /* 摇杆四通道转成“以 0 为中点”的控制量 */
    ch[0] = (int16_t)(ch[0] - 992);
    ch[1] = (int16_t)(ch[1] - 992);
    ch[2] = (int16_t)(ch[2] - 992);
    ch[3] = (int16_t)(ch[3] - 992);
    ch_or[0] = ch[0];
    ch_or[1] = ch[1];
    ch_or[2] = ch[2];
    ch_or[3] = ch[3];

    /* 摇杆死区，消除中点抖动 */
    ch[0] = RC_ApplyStickDeadband(ch[0]);
    ch[1] = RC_ApplyStickDeadband(ch[1]);
    ch[2] = RC_ApplyStickDeadband(ch[2]);
    ch[3] = RC_ApplyStickDeadband(ch[3]);

    /* 以下为开关通道离散映射（按你当前 ELRS/遥控器标定值） */
    if (ch[4] == 191) {
        ch[4] = 1;
    } else if (ch[4] == 1792) {
        ch[4] = 3;
    }

    if (ch[5] == 191) {
        ch[5] = 1;
    } else if (ch[5] == 997) {
        ch[5] = 2;
    } else if (ch[5] == 1792) {
        ch[5] = 3;
    }

    if (ch[6] == 191) {
        ch[6] = 1;
    } else if (ch[6] == 997) {
        ch[6] = 2;
    } else if (ch[6] == 1792) {
        ch[6] = 3;
    }

    if (ch[7] == 191) {
        ch[7] = 1;
    } else if (ch[7] == 1792) {
        ch[7] = 3;
    }

    if (ch[8] == 191) {
        ch[8] = 1;
    } else if (ch[8] == 1792) {
        ch[8] = 3;
    }

    if (ch[9] == 191) {
        ch[9] = 1;
    } else if (ch[9] == 1792) {
        ch[9] = 3;
    }

    /* 上报“最新 RC 解析成功” */
    remote_data_ready = 1U;
    elrs_frame_ok_cnt++;
}

/**
 * @brief 读取指定通道值（线程安全由 int16_t 原子读保障，典型 Cortex-M 可接受）
 * @param num 通道号 0~9
 * @return 通道值；超范围返回 0
 */
int16_t RC_Receive_ch(uint8_t num)
{
    RC_NetTimeoutCheck();

    if (num > 9U)
    {
        return 0;
    }

    return ch[num];
}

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
