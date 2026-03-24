#ifndef __RC_H
#define __RC_H

#include "main.h"

#define ELRS_FRAME_LENGTH 32

// ȫ�ֱ�������
extern volatile uint8_t remote_data_ready;
extern uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];  // ˫������֮һ
extern volatile uint8_t current_buf_idx;

// ��������
void ELRS_UART2_Start(void);
void ELRSDataProcess(const uint8_t *rdata);
void Channel_optimization(int16_t *value);
int16_t RC_Receive_ch(uint8_t num);

#endif /* __RC_H */
