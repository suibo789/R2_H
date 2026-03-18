#ifndef __RC_H
#define __RC_H

#include "main.h"

#define ELRS_FRAME_LENGTH 32

// 全局变量声明
extern volatile uint8_t remote_data_ready;
extern int16_t ch[10];
extern uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];  // 双缓冲区之一
extern volatile uint8_t current_buf_idx;

// 函数声明
void ELRS_UART2_Start(void);
void ELRSDataProcess(const uint8_t *rdata);
void Channel_optimization(int16_t *value);

#endif /* __RC_H */
