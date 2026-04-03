#ifndef __RC_H
#define __RC_H

#include "main.h"

#define ELRS_FRAME_LENGTH 32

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
void Channel_optimization(int16_t *value);
int16_t RC_Receive_ch(uint8_t num);

#endif /* __RC_H */
