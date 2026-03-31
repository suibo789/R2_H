#include "rc.h"
#include "usart.h"
#include "dma.h"
#include <stdio.h>
#include <string.h>

#define RC_STICK_DEADBAND 20  // ch0~ch3摇杆统一死区，小于该值直接归零

uint8_t elrs_rx_buffer[2][ELRS_FRAME_LENGTH];
volatile uint8_t remote_data_ready = 0;
static volatile int16_t ch[10] = {0};
// rc.c 中添加
volatile uint8_t current_buf_idx = 0;  // 双缓冲索引（0或1），volatile防止编译器优化

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

static int16_t RC_ApplyStickDeadband(int16_t value)
{
    if ((value > -RC_STICK_DEADBAND) && (value < RC_STICK_DEADBAND)) {
        return 0;
    }
    return value;
}

void ELRS_UART2_Start(void)
{
    current_buf_idx = 0U;
    memset(elrs_rx_buffer, 0, sizeof(elrs_rx_buffer));

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, elrs_rx_buffer[current_buf_idx], ELRS_FRAME_LENGTH) != HAL_OK) {
        Error_Handler();
    }
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
}

void ELRS_UART2_RxEventHandler(uint16_t size)
{
    if ((size > 4U) && (size <= ELRS_FRAME_LENGTH)) {
        ELRSDataProcess(elrs_rx_buffer[current_buf_idx]);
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
    // 严格校验帧头、固定长度、帧类型（必须保留的校验）
    // 0xC8：CRSF帧头；0x18：帧长度（十进制24）；0x16：RC通道数据类型
    if (rdata[0] != 0xC8 || rdata[1] != 0x18 || rdata[2] != 0x16) {
        remote_data_ready = 0;  // 校验失败，标记数据未就绪
//		printf("ELRS数据校验失败: %02X %02X %02X\n", rdata[0], rdata[1], rdata[2]);
        return;
    }

    // 解析10个RC通道（CRSF紧凑编码：每个通道11位，共10×11=110位，占用14字节）
    // 注意：rdata[3]到rdata[16]是通道数据区（共14字节），rdata[17]通常是CRC校验位（此处暂不处理）
    ch[0] = ((rdata[3] << 0) | (rdata[4] << 8)) & 0x07FF;  // 11位掩码（0x07FF=2047）
    ch[1] = ((rdata[4] >> 3) | (rdata[5] << 5)) & 0x07FF;
    ch[2] = ((rdata[5] >> 6) | (rdata[6] << 2) | (rdata[7] << 10)) & 0x07FF;
    ch[3] = ((rdata[7] >> 1) | (rdata[8] << 7)) & 0x07FF;
		
		ch[0]=ch[0]-992;
		ch[1]=ch[1]-992;
		ch[2]=ch[2]-992;
		ch[3]=ch[3]-992;

        ch[0] = RC_ApplyStickDeadband(ch[0]);
        ch[1] = RC_ApplyStickDeadband(ch[1]);
        ch[2] = RC_ApplyStickDeadband(ch[2]);
        ch[3] = RC_ApplyStickDeadband(ch[3]);
		
//191 1792 997	
	
    ch[4] = ((rdata[8] >> 4) | (rdata[9] << 4)) & 0x07FF;
	{
		if(ch[4]==191){ch[4] = 1;}else if(ch[4]==1792){ch[4]=3;}
	}	
    ch[5] = ((rdata[9] >> 7) | (rdata[10] << 1) | (rdata[11] << 9)) & 0x07FF;
	{
		if(ch[5]==191){ch[5]=1;}else if(ch[5] == 997){ch[5]=2;}else if(ch[5]==1792){ch[5]=3;}
	}
	
    ch[6] = ((rdata[11] >> 2) | (rdata[12] << 6)) & 0x07FF;
	{
		if(ch[6]==191){ch[6]=1;}else if(ch[6] == 997){ch[6]=2;}else if(ch[6]==1792){ch[6]=3;}
	}
    ch[7] = ((rdata[12] >> 5) | (rdata[13] << 3)) & 0x07FF;
	{
		if(ch[7]==191){ch[7]=0;}else if(ch[7]==1792){ch[7]=1;}
	}
    ch[8] = ((rdata[14] << 0) | (rdata[15] << 8)) & 0x07FF;  // 第9个通道
	{
		if(ch[8]==191){ch[8]=1;}else if(ch[8]==1792){ch[8]=3;}
	}
    ch[9] = ((rdata[15] >> 3) | (rdata[16] << 5)) & 0x07FF;  // 第10个通道
	{
		if(ch[9]==191){ch[9]=1;}else if(ch[9]==1792){ch[9]=3;}
	}


        remote_data_ready = 1;
        
//      printf("ELRS数据解析成功 - CH0:%d\n", ch[0]);  // 调试输出

}
/*获取通道值函数*/
int16_t RC_Receive_ch(uint8_t num)
{
    if (num > 9)
    {
        return 0;
    }

    return ch[num];
}
