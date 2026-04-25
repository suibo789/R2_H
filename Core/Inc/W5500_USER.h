#ifndef __W5500_USER_H
#define __W5500_USER_H	
#include "W5500.h"
#include <stdint.h>

extern unsigned int W5500_Send_Delay_Counter;

/* Legacy platform setup helpers. */
void RCC_Configuration(void);
void NVIC_Configuration(void);
void Timer2_Init_Config(void);
void System_Initialization(void);
void Delay(unsigned int d);

/* W5500 lifecycle and mode configuration. */
void W5500_Initialization(void);
void Load_Net_Parameters_Client(void);
void Load_Net_Parameters_Server(void);
void Load_Net_Parameters_UDP(void);
void W5500_Socket_Set(void);

/* Socket RX processing entry: read bytes and parse NET control frames. */
void Process_Socket_Data(SOCKET s);

/* Latest yaw value from NET frame payload (raw int16). */
int16_t NetCtrl_GetYawRaw(void);
uint32_t NetCtrl_GetAgeMs(void);

/* NET control parser debug counters. */
void NetCtrl_GetDebugCounters(uint32_t *rx_bytes, uint32_t *frame_ok, uint32_t *frame_crc_err, uint32_t *frame_format_err);

#endif
