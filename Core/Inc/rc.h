#ifndef __RC_H
#define __RC_H

#include "main.h"

#define ELRS_FRAME_LENGTH 32

/* 当前控制输入源：由 rc.c 仲裁后供上层任务判断 */
typedef enum
{
    RC_INPUT_SOURCE_SAFE = 0U,  // 安全模式：NET/RC 都不可用，通道使用安全默认值
    RC_INPUT_SOURCE_NET  = 1U,  // 网口模式：使用 W5500 上位机下发的通道
    RC_INPUT_SOURCE_RC   = 2U   // 遥控器模式：使用 ELRS/CRSF 遥控器通道
} RC_InputSource_t;

// Global variables
extern volatile uint8_t remote_data_ready;
extern uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];  // One of the double buffers
extern volatile uint8_t current_buf_idx;
extern volatile uint32_t elrs_rx_event_cnt;
extern volatile uint32_t elrs_rx_bytes_cnt;
extern volatile uint32_t elrs_frame_ok_cnt;
extern volatile uint32_t elrs_frame_fail_cnt;

// Function declarations
void ELRS_UART2_Start(void);
void ELRS_UART2_RxEventHandler(uint16_t size);
void ELRSDataProcess(const uint8_t *rdata);
void RC_NetControl_Enable(uint8_t enable);
uint8_t RC_NetControl_IsEnabled(void);
void RC_NetControl_UpdateChannels(const int16_t *channels, uint8_t count);
RC_InputSource_t RC_GetInputSource(void);
uint32_t RC_GetNetAgeMs(void);
uint32_t RC_GetRcAgeMs(void);
void Channel_optimization(int16_t *value);
int16_t RC_Receive_ch(uint8_t num);
int16_t RC_Receive_ORch(uint8_t num);

#endif /* __RC_H */
