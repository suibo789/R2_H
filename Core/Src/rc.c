#include "rc.h"
#include "usart.h"
#include "dma.h"
#include <stdio.h>
#include <string.h>

#define RC_STICK_DEADBAND 20
#define CRSF_ADDRESS_FLIGHT_CONTROLLER 0xC8U
#define CRSF_FRAME_TYPE_RC_CHANNELS    0x16U
#define CRSF_RC_FRAME_LEN              0x18U
#define CRSF_LEN_MIN                   2U
#define CRSF_LEN_MAX                   62U
#define ELRS_STREAM_BUF_SIZE           128U

uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];
volatile uint8_t remote_data_ready = 0;
static volatile int16_t ch[10] = {0};
volatile uint8_t current_buf_idx = 0;

volatile uint32_t elrs_rx_event_cnt = 0U;
volatile uint32_t elrs_rx_bytes_cnt = 0U;
volatile uint32_t elrs_frame_ok_cnt = 0U;
volatile uint32_t elrs_frame_fail_cnt = 0U;

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

static uint8_t elrs_stream_buf[ELRS_STREAM_BUF_SIZE];
static uint16_t elrs_stream_len = 0U;

static int16_t RC_ApplyStickDeadband(int16_t value)
{
    if ((value > -RC_STICK_DEADBAND) && (value < RC_STICK_DEADBAND)) {
        return 0;
    }
    return value;
}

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

static void ELRS_StreamConsume(uint16_t size)
{
    if (size >= elrs_stream_len) {
        elrs_stream_len = 0U;
        return;
    }
    memmove(elrs_stream_buf, &elrs_stream_buf[size], elrs_stream_len - size);
    elrs_stream_len = (uint16_t)(elrs_stream_len - size);
}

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

void ELRS_UART2_RxEventHandler(uint16_t size)
{
    elrs_rx_event_cnt++;

    if ((size > 0U) && (size <= ELRS_FRAME_LENGTH)) {
        elrs_rx_bytes_cnt += size;
        ELRS_StreamPush(elrs_rx_buffer[current_buf_idx], size);

        while (elrs_stream_len >= 3U) {
            uint16_t head = 0U;
            while ((head < elrs_stream_len) &&
                   (elrs_stream_buf[head] != CRSF_ADDRESS_FLIGHT_CONTROLLER)) {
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

void ELRSDataProcess(const uint8_t *rdata)
{
    if ((rdata == NULL) ||
        (rdata[0] != CRSF_ADDRESS_FLIGHT_CONTROLLER) ||
        (rdata[1] != CRSF_RC_FRAME_LEN) ||
        (rdata[2] != CRSF_FRAME_TYPE_RC_CHANNELS)) {
        remote_data_ready = 0U;
        elrs_frame_fail_cnt++;
        return;
    }

    const uint8_t *payload = &rdata[3];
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

    ch[0] = (int16_t)(ch[0] - 992);
    ch[1] = (int16_t)(ch[1] - 992);
    ch[2] = (int16_t)(ch[2] - 992);
    ch[3] = (int16_t)(ch[3] - 992);

    ch[0] = RC_ApplyStickDeadband(ch[0]);
    ch[1] = RC_ApplyStickDeadband(ch[1]);
    ch[2] = RC_ApplyStickDeadband(ch[2]);
    ch[3] = RC_ApplyStickDeadband(ch[3]);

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
        ch[7] = 0;
    } else if (ch[7] == 1792) {
        ch[7] = 1;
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

    remote_data_ready = 1U;
    elrs_frame_ok_cnt++;
}

/* Get channel value */
int16_t RC_Receive_ch(uint8_t num)
{
    if (num > 9U)
    {
        return 0;
    }

    return ch[num];
}
