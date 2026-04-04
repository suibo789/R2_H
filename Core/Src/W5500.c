/**********************************************************************************
 * 文件名  ：W5500.c
 * 描述    ：W5500 驱动函数库
**********************************************************************************/
#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_gpio.h"
#include "W5500.h"	
#include "stdio.h"	

SPI_HandleTypeDef hspi1;  // SPI句柄

/***************----- 网络参数变量定义 -----***************/
unsigned char Gateway_IP[4];		//网关IP地址 
unsigned char Sub_Mask[4];			//子网掩码 
unsigned char Phy_Addr[6];			//物理地址(MAC) 
unsigned char IP_Addr[4];				//本机IP地址 

unsigned char S0_Port[2];				//端口0的端口号(5000) 
unsigned char S0_DIP[4];				//端口0目的IP地址 
unsigned char S0_DPort[2];			//端口0目的端口号(6000) 

unsigned char UDP_DIPR[4];			//UDP(广播)模式,目的主机IP地址
unsigned char UDP_DPORT[2];			//UDP(广播)模式,目的主机端口号

/***************----- 端口的运行模式 -----***************/
unsigned char S0_Mode = 3;				//端口0的运行模式,0:TCP服务器模式,1:TCP客户端模式,2:UDP(广播)模式

/***************----- 端口的运行状态 -----***************/
unsigned char S0_State = 0;			//端口0状态记录,1:端口完成初始化,2端口完成连接(可以正常传输数据) 

/***************----- 端口收发数据的状态 -----***************/
unsigned char S0_Data;					//端口0接收和发送数据的状态,1:端口接收到数据,2:端口发送数据完成 

/***************----- 端口数据缓冲区 -----***************/
unsigned char Rx_Buffer[2048];	//端口接收数据缓冲区 
unsigned char Tx_Buffer[2048];	//端口发送数据缓冲区 

unsigned char W5500_Interrupt;	//W5500中断标志(0:无中断,1:有中断)
unsigned char W5500_Present = FALSE; // W5500芯片在线标志

/* 前置声明：用于芯片在线检测 */
unsigned char Read_W5500_1Byte(unsigned short reg);

/* 通过版本寄存器判断芯片是否真实在线（W5500 VERR 固定为 0x04） */
static unsigned char W5500_IsChipPresent(void)
{
    uint8_t ver1 = Read_W5500_1Byte(VERR);
    uint8_t ver2 = Read_W5500_1Byte(VERR);
    return (unsigned char)((ver1 == 0x04U) && (ver2 == 0x04U));
}

/*******************************************************************************
* 函数名  : W5500_GPIO_Configuration
* 描述    : W5500 GPIO初始化配置
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void W5500_GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    /* 使能时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    
    /* RST引脚 */
    GPIO_InitStruct.Pin = W5500_RST;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(W5500_RST_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_RESET);
    
    /* CS引脚 */
    GPIO_InitStruct.Pin = W5500_SCS;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(W5500_SCS_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}

/*******************************************************************************
* 函数名  : SPI_Configuration
* 描述    : W5500 SPI初始化配置(STM32 SPI1)
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void SPI_Configuration(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    /* SPI引脚配置 */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // SCK, MISO, MOSI
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    /* SPI配置 */
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

/*******************************************************************************
* 函数名  : SPI1_Send_Byte
* 描述    : SPI1发送1个字节数据
* 输入    : dat:待发送的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void SPI1_Send_Byte(unsigned char dat)
{
    HAL_SPI_Transmit(&hspi1, &dat, 1, HAL_MAX_DELAY);
}

/*******************************************************************************
* 函数名  : SPI1_Send_Short
* 描述    : SPI1发送2个字节数据(16位)
* 输入    : dat:待发送的16位数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void SPI1_Send_Short(unsigned short dat)
{
    unsigned char buffer[2];
    buffer[0] = dat >> 8;  // 高位
    buffer[1] = dat & 0xFF; // 低位
    HAL_SPI_Transmit(&hspi1, buffer, 2, HAL_MAX_DELAY);
}

/*******************************************************************************
* 函数名  : Write_W5500_1Byte
* 描述    : 通过SPI1向指定地址寄存器写1个字节数据
* 输入    : reg:16位寄存器地址,dat:待写入的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_1Byte(unsigned short reg, unsigned char dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平

	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(FDM1|RWB_WRITE|COMMON_R); //通过SPI1写控制字节,1个字节数据长度,写数据,选择通用寄存器
	SPI1_Send_Byte(dat); //写1个字节数据

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_2Byte
* 描述    : 通过SPI1向指定地址寄存器写2个字节数据
* 输入    : reg:16位寄存器地址,dat:16位待写入的数据(2个字节)
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_2Byte(unsigned short reg, unsigned short dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平
		
	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(FDM2|RWB_WRITE|COMMON_R); //通过SPI1写控制字节,2个字节数据长度,写数据,选择通用寄存器
	SPI1_Send_Short(dat); //写16位数据

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_nByte
* 描述    : 通过SPI1向指定地址寄存器写n个字节数据
* 输入    : reg:16位寄存器地址,*dat_ptr:待写入数据缓冲区指针,size:待写入的数据长度
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_nByte(unsigned short reg, unsigned char *dat_ptr, unsigned short size)
{
	unsigned short i;

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平	
		
	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(VDM|RWB_WRITE|COMMON_R); //通过SPI1写控制字节,N个字节数据长度,写数据,选择通用寄存器

	for(i=0;i<size;i++) //循环将缓冲区的size个字节数据写入W5500
	{
		SPI1_Send_Byte(*dat_ptr++); //写一个字节数据
	}

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_1Byte
* 描述    : 通过SPI1向指定端口寄存器写1个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,dat:待写入的数据
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_1Byte(SOCKET s, unsigned short reg, unsigned char dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平	
		
	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(FDM1|RWB_WRITE|(s*0x20+0x08)); //通过SPI1写控制字节,1个字节数据长度,写数据,选择端口s的寄存器
	SPI1_Send_Byte(dat); //写1个字节数据

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_2Byte
* 描述    : 通过SPI1向指定端口寄存器写2个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,dat:16位待写入的数据(2个字节)
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_2Byte(SOCKET s, unsigned short reg, unsigned short dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平
			
	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(FDM2|RWB_WRITE|(s*0x20+0x08)); //通过SPI1写控制字节,2个字节数据长度,写数据,选择端口s的寄存器
	SPI1_Send_Short(dat); //写16位数据

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Write_W5500_SOCK_4Byte
* 描述    : 通过SPI1向指定端口寄存器写4个字节数据
* 输入    : s:端口号,reg:16位寄存器地址,*dat_ptr:待写入的4个字节缓冲区指针
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_W5500_SOCK_4Byte(SOCKET s, unsigned short reg, unsigned char *dat_ptr)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平
			
	SPI1_Send_Short(reg); //通过SPI1写16位寄存器地址
	SPI1_Send_Byte(FDM4|RWB_WRITE|(s*0x20+0x08)); //通过SPI1写控制字节,4个字节数据长度,写数据,选择端口s的寄存器

	SPI1_Send_Byte(*dat_ptr++); //写第1个字节数据
	SPI1_Send_Byte(*dat_ptr++); //写第2个字节数据
	SPI1_Send_Byte(*dat_ptr++); //写第3个字节数据
	SPI1_Send_Byte(*dat_ptr++); //写第4个字节数据

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平
}

/*******************************************************************************
* 函数名  : Read_W5500_1Byte
* 描述    : 读W5500指定地址寄存器的1个字节数据
* 输入    : reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的1个字节数据
* 说明    : 无
*******************************************************************************/
unsigned char Read_W5500_1Byte(unsigned short reg)
{
    unsigned char i;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    
    // 发送地址
    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM1 | RWB_READ | COMMON_R;
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    
    // 发送哑数据读取响应
    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}

/*******************************************************************************
* 函数名  : Read_W5500_SOCK_1Byte
* 描述    : 读W5500指定端口寄存器的1个字节数据
* 输入    : s:端口号,reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的1个字节数据
* 说明    : 无
*******************************************************************************/
unsigned char Read_W5500_SOCK_1Byte(SOCKET s, unsigned short reg)
{
    unsigned char i;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    
    // 发送地址
    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM1 | RWB_READ | (s*0x20+0x08);
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    
    // 发送哑数据读取响应
    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}

/*******************************************************************************
* 函数名  : Read_W5500_SOCK_2Byte
* 描述    : 读W5500指定端口寄存器的2个字节数据
* 输入    : s:端口号,reg:16位寄存器地址
* 输出    : 无
* 返回值  : 读取到寄存器的2个字节数据(16位)
* 说明    : 无
*******************************************************************************/
unsigned short Read_W5500_SOCK_2Byte(SOCKET s, unsigned short reg)
{
    unsigned short i = 0;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    
    // 发送地址和控制字节
    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM2 | RWB_READ | (s*0x20+0x08);
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    
    // 读取高位
    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0] << 8;
    
    // 读取低位
    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i |= rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}

/*******************************************************************************
* 函数名  : Read_SOCK_Data_Buffer
* 描述    : 从W5500接收数据缓冲区中读取数据
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针
* 输出    : 无
* 返回值  : 读取到的数据长度,rx_size个字节
* 说明    : 无
*******************************************************************************/
unsigned short Read_SOCK_Data_Buffer(SOCKET s, unsigned char *dat_ptr)
{
	unsigned short rx_size;
	unsigned short offset, offset1;
	unsigned short i;
	uint8_t tx_data, rx_data;

	rx_size = Read_W5500_SOCK_2Byte(s, Sn_RX_RSR);
	if(rx_size == 0) return 0; //没接收到数据则返回
	if(rx_size > 1460) rx_size = 1460;

	offset = Read_W5500_SOCK_2Byte(s, Sn_RX_RD);
	offset1 = offset;
	offset &= (S_RX_SIZE-1); //计算实际的物理地址

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平

	// 发送地址和控制字节
	SPI1_Send_Short(offset);
	SPI1_Send_Byte(VDM | RWB_READ | (s*0x20+0x18));
	
	// 丢弃第一个返回数据
	tx_data = 0x00;
	HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
	
	if((offset + rx_size) < S_RX_SIZE) //如果最大地址未超过W5500接收缓冲区寄存器的最大地址
	{
		for(i = 0; i < rx_size; i++) //循环读取rx_size个字节数据
		{
			tx_data = 0x00; //发送一个哑数据
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr = rx_data; //将读取到的数据保存到数据保存缓冲区
			dat_ptr++; //数据保存缓冲区指针地址自增1
		}
	}
	else //如果最大地址超过W5500接收缓冲区寄存器的最大地址
	{
		offset = S_RX_SIZE - offset;
		for(i = 0; i < offset; i++) //循环读取出前offset个字节数据
		{
			tx_data = 0x00; //发送一个哑数据
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr = rx_data; //将读取到的数据保存到数据保存缓冲区
			dat_ptr++; //数据保存缓冲区指针地址自增1
		}
		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平

		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平

		// 重新从地址0开始读取
		SPI1_Send_Short(0x00);
		SPI1_Send_Byte(VDM | RWB_READ | (s*0x20+0x18));
		
		// 丢弃第一个返回数据
		tx_data = 0x00;
		HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);

		for(; i < rx_size; i++) //循环读取后rx_size-offset个字节数据
		{
			tx_data = 0x00; //发送一个哑数据
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr = rx_data; //将读取到的数据保存到数据保存缓冲区
			dat_ptr++; //数据保存缓冲区指针地址自增1
		}
	}
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平

	offset1 += rx_size; //更新实际物理地址,即下次读取接收到的数据的起始地址
	Write_W5500_SOCK_2Byte(s, Sn_RX_RD, offset1);
	Write_W5500_SOCK_1Byte(s, Sn_CR, RECV); //发送启动接收命令
	return rx_size; //返回接收到数据的长度
}

/*******************************************************************************
* 函数名  : Write_SOCK_Data_Buffer
* 描述    : 将数据写入W5500的数据发送缓冲区
* 输入    : s:端口号,*dat_ptr:数据保存缓冲区指针,size:待写入数据的长度
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Write_SOCK_Data_Buffer(SOCKET s, unsigned char *dat_ptr, unsigned short size)
{
	unsigned short offset, offset1;
	unsigned short i;

	//如果是UDP模式,可以在此设置目的主机的IP和端口号
	if((Read_W5500_SOCK_1Byte(s, Sn_MR) & 0x0f) != SOCK_UDP) //如果Socket打开失败
	{		
		Write_W5500_SOCK_4Byte(s, Sn_DIPR, UDP_DIPR); //设置目的主机IP  		
		Write_W5500_SOCK_2Byte(s, Sn_DPORTR, UDP_DPORT[0]*256 + UDP_DPORT[1]); //设置目的主机端口号				
	}

	offset = Read_W5500_SOCK_2Byte(s, Sn_TX_WR);
	offset1 = offset;
	offset &= (S_TX_SIZE-1); //计算实际的物理地址

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平

	SPI1_Send_Short(offset); //写16位地址
	SPI1_Send_Byte(VDM | RWB_WRITE | (s*0x20+0x10)); //写控制字节,N个字节数据长度,写数据,选择端口s的寄存器

	if((offset + size) < S_TX_SIZE) //如果最大地址未超过W5500发送缓冲区寄存器的最大地址
	{
		for(i = 0; i < size; i++) //循环写入size个字节数据
		{
			SPI1_Send_Byte(*dat_ptr++); //写入一个字节的数据		
		}
	}
	else //如果最大地址超过W5500发送缓冲区寄存器的最大地址
	{
		offset = S_TX_SIZE - offset;
		for(i = 0; i < offset; i++) //循环写入前offset个字节数据
		{
			SPI1_Send_Byte(*dat_ptr++); //写入一个字节的数据
		}
		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平

		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET); //置W5500的SCS为低电平

		SPI1_Send_Short(0x00); //写16位地址
		SPI1_Send_Byte(VDM | RWB_WRITE | (s*0x20+0x10)); //写控制字节,N个字节数据长度,写数据,选择端口s的寄存器

		for(; i < size; i++) //循环写入size-offset个字节数据
		{
			SPI1_Send_Byte(*dat_ptr++); //写入一个字节的数据
		}
	}
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET); //置W5500的SCS为高电平

	offset1 += size; //更新实际物理地址,即下次写待发送数据到发送数据缓冲区的起始地址
	Write_W5500_SOCK_2Byte(s, Sn_TX_WR, offset1);
	Write_W5500_SOCK_1Byte(s, Sn_CR, SEND); //发送启动发送命令				
}

/*******************************************************************************
* 函数名  : W5500_Hardware_Reset
* 描述    : 硬件复位W5500
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : W5500的复位引脚保持低电平至少500us以上,才能重围W5500
*******************************************************************************/
void W5500_Hardware_Reset(void)
{
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_RESET); //复位引脚拉低
    Delay(50);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_SET); //复位引脚拉高
    Delay(200);

    /* 先判芯片在不在线：不在线时直接跳过，避免误判“连接成功” */
    W5500_Present = W5500_IsChipPresent();
    if (W5500_Present == FALSE) {
        printf("未检测到W5500芯片，跳过以太网初始化\n");
        return;
    }

    // 添加超时等待，最多等待3秒
    uint32_t timeout = 3000U;
    uint32_t start_time = HAL_GetTick();
    
    while((Read_W5500_1Byte(PHYCFGR) & LINK) == 0U) {
        if (HAL_GetTick() - start_time > timeout) {
            printf("警告：W5500以太网连接超时！请检查网线连接。\n");
            printf("继续启动系统...\n");
            break;
        }
        Delay(10); // 稍微延时一下，避免过于频繁读取
    }
    
    if ((Read_W5500_1Byte(PHYCFGR) & LINK) != 0U) {
        printf("W5500以太网连接成功\n");
    }
}
//void W5500_Hardware_Reset(void)
//{
//	HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_RESET); //复位引脚拉低
//	Delay(50);
//	HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_SET); //复位引脚拉高
//	Delay(200);
//	while((Read_W5500_1Byte(PHYCFGR) & LINK) == 0); //等待以太网连接完成
//}

/*******************************************************************************
* 函数名  : W5500_Init
* 描述    : 初始化W5500寄存器函数
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 在使用W5500之前，先对W5500初始化
*******************************************************************************/
void W5500_Init(void)
{
	uint8_t i = 0;

	Write_W5500_1Byte(MR, RST); //软件复位W5500,置1有效,复位后自动清0
	Delay(10); //延时10ms,自己定义该函数

	//设置网关(Gateway)的IP地址,Gateway_IP为4字节unsigned char数组,自己定义 
	//使用网关可以使通信突破子网的局限，通过网关可以访问到其它子网或进入Internet
	Write_W5500_nByte(GAR, Gateway_IP, 4);
			
	//设置子网掩码(MASK)值,SUB_MASK为4字节unsigned char数组,自己定义
	//子网掩码用于子网运算
	Write_W5500_nByte(SUBR, Sub_Mask, 4);		
	
	//设置物理地址,PHY_ADDR为6字节unsigned char数组,自己定义,用于唯一标识网络设备的物理地址值
	//该地址值需要到IEEE申请，按照OUI的规定，前3个字节为厂商代码，后三个字节为产品序号
	//如果自己定义物理地址，注意第一个字节必须为偶数
	Write_W5500_nByte(SHAR, Phy_Addr, 6);		

	//设置本机的IP地址,IP_ADDR为4字节unsigned char数组,自己定义
	//注意，网关IP必须与本机IP属于同一个子网，否则本机将无法找到网关
	Write_W5500_nByte(SIPR, IP_Addr, 4);		
	
	//设置发送缓冲区和接收缓冲区的大小，参考W5500数据手册
	for(i = 0; i < 8; i++)
	{
		Write_W5500_SOCK_1Byte(i, Sn_RXBUF_SIZE, 0x02); //Socket Rx memory size=2k
		Write_W5500_SOCK_1Byte(i, Sn_TXBUF_SIZE, 0x02); //Socket Tx memory size=2k
	}

	//设置重试时间，默认为2000(200ms) 
	//每一单位数值为100微秒,初始化时值设为2000(0x07D0),等于200毫秒
	Write_W5500_2Byte(RTR, 0x07d0);

	//设置重试次数，默认为8次 
	//如果重发的次数超过设定值,则产生超时中断(相关的端口中断寄存器中的Sn_IR 超时位(TIMEOUT)置"1")
	Write_W5500_1Byte(RCR, 8);
}

/*******************************************************************************
* 函数名  : Detect_Gateway
* 描述    : 检查网关服务器
* 输入    : 无
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 无
*******************************************************************************/
unsigned char Detect_Gateway(void)
{
    if (W5500_Present == FALSE) {
        return FALSE;
    }

	unsigned char ip_adde[4];
	ip_adde[0] = IP_Addr[0] + 1;
	ip_adde[1] = IP_Addr[1] + 1;
	ip_adde[2] = IP_Addr[2] + 1;
	ip_adde[3] = IP_Addr[3] + 1;

	//检查网关及获取网关的物理地址
	Write_W5500_SOCK_4Byte(0, Sn_DIPR, ip_adde); //向目的地址寄存器写入与本机IP不同的IP值
	Write_W5500_SOCK_1Byte(0, Sn_MR, MR_TCP); //设置socket为TCP模式
	Write_W5500_SOCK_1Byte(0, Sn_CR, OPEN); //打开Socket	
	Delay(5); //延时5ms 	
	
	if(Read_W5500_SOCK_1Byte(0, Sn_SR) != SOCK_INIT) //如果socket打开失败
	{
		Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE); //打开不成功,关闭Socket
		return FALSE; //返回FALSE(0x00)
	}

	Write_W5500_SOCK_1Byte(0, Sn_CR, CONNECT); //设置Socket为Connect模式						

    uint32_t start_time = HAL_GetTick();

	do
	{
		uint8_t j = 0;
        uint8_t dhar[6];
        uint8_t all_ff = 1U;
        uint8_t all_00 = 1U;
		j = Read_W5500_SOCK_1Byte(0, Sn_IR); //读取Socket0中断标志寄存器
		if(j != 0)
			Write_W5500_SOCK_1Byte(0, Sn_IR, j);
		Delay(5); //延时5ms 

        if ((HAL_GetTick() - start_time) > 1000U) {
            Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE); //关闭Socket
            return FALSE;
        }

		if((j & IR_TIMEOUT) == IR_TIMEOUT)
		{
			return FALSE;	
		}

        /* DHAR 必须不是全 0xFF 也不是全 0x00，才认为网关MAC解析成功 */
        for (uint8_t idx = 0U; idx < 6U; idx++) {
            dhar[idx] = Read_W5500_SOCK_1Byte(0, (uint16_t)(Sn_DHAR + idx));
            if (dhar[idx] != 0xFFU) all_ff = 0U;
            if (dhar[idx] != 0x00U) all_00 = 0U;
        }
        if ((all_ff == 0U) && (all_00 == 0U)) {
            Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE); //关闭Socket
            return TRUE;
        }
	} while(1);
}

/*******************************************************************************
* 函数名  : Socket_Init
* 描述    : 指定Socket(0~7)初始化
* 输入    : s:待初始化的端口
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void Socket_Init(SOCKET s)
{
	//设置分片长度，参考W5500数据手册，该值可以不修改	
	Write_W5500_SOCK_2Byte(0, Sn_MSSR, 1460); //最大分片字节数=1460(0x5b4)
	
	//设置指定端口
	switch(s)
	{
		case 0:
			//设置端口0的端口号
			Write_W5500_SOCK_2Byte(0, Sn_PORT, S0_Port[0]*256 + S0_Port[1]);
			//设置端口0目的(远程)端口号
			Write_W5500_SOCK_2Byte(0, Sn_DPORTR, S0_DPort[0]*256 + S0_DPort[1]);
			//设置端口0目的(远程)IP地址
			Write_W5500_SOCK_4Byte(0, Sn_DIPR, S0_DIP);			
			break;

		case 1:
			break;

		case 2:
			break;

		case 3:
			break;

		case 4:
			break;

		case 5:
			break;

		case 6:
			break;

		case 7:
			break;

		default:
			break;
	}
}

/*******************************************************************************
* 函数名  : Socket_Connect
* 描述    : 设置指定Socket(0~7)为客户端与远程服务器连接
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 当本机Socket工作在客户端模式时,引用该程序,与远程服务器建立连接
*			如果启动连接后出现超时中断，则与服务器连接失败,需要重新调用该程序连接
*			该程序每调用一次,就与服务器产生一次连接
*******************************************************************************/
unsigned char Socket_Connect(SOCKET s)
{
	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_TCP); //设置socket为TCP模式
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN); //打开Socket
	Delay(5); //延时5ms
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_INIT) //如果socket打开失败
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE); //打开不成功,关闭Socket
		return FALSE; //返回FALSE(0x00)
	}
	Write_W5500_SOCK_1Byte(s, Sn_CR, CONNECT); //设置Socket为Connect模式
	return TRUE; //返回TRUE,设置成功
}

/*******************************************************************************
* 函数名  : Socket_Listen
* 描述    : 设置指定Socket(0~7)作为服务器等待远程主机的连接
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 当本机Socket工作在服务器模式时,引用该程序,等等远程主机的连接
*			该程序只调用一次,就使W5500设置为服务器模式
*******************************************************************************/
unsigned char Socket_Listen(SOCKET s)
{
	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_TCP); //设置socket为TCP模式 
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN); //打开Socket	
	Delay(5); //延时5ms
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_INIT) //如果socket打开失败
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE); //打开不成功,关闭Socket
		return FALSE; //返回FALSE(0x00)
	}	
	Write_W5500_SOCK_1Byte(s, Sn_CR, LISTEN); //设置Socket为侦听模式	
	Delay(5); //延时5ms
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_LISTEN) //如果socket设置失败
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE); //设置不成功,关闭Socket
		return FALSE; //返回FALSE(0x00)
	}

	return TRUE;

	//至此完成了Socket的打开和设置侦听工作,至于远程客户端是否与它建立连接,则需要等待Socket中断，
	//以判断Socket的连接是否成功。参考W5500数据手册的Socket中断状态
	//在服务器侦听模式不需要设置目的IP和目的端口号
}

/*******************************************************************************
* 函数名  : Socket_UDP
* 描述    : 设置指定Socket(0~7)为UDP模式
* 输入    : s:待设定的端口
* 输出    : 无
* 返回值  : 成功返回TRUE(0xFF),失败返回FALSE(0x00)
* 说明    : 如果Socket工作在UDP模式,引用该程序,在UDP模式下,Socket通信不需要建立连接
*			该程序只调用一次，就使W5500设置为UDP模式
*******************************************************************************/
unsigned char Socket_UDP(SOCKET s)
{
	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_UDP); //设置Socket为UDP模式*/
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN); //打开Socket*/
	Delay(5); //延时5ms
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_UDP) //如果Socket打开失败
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE); //打开不成功,关闭Socket
		return FALSE; //返回FALSE(0x00)
	}
	else
		return TRUE;

	//至此完成了Socket的打开和UDP模式设置,在这种模式下它不需要与远程主机建立连接
	//因为Socket不需要建立连接,所以在发送数据前都可以设置目的主机IP和目的Socket的端口号
	//如果目的主机IP和目的Socket的端口号是固定的,在运行过程中没有改变,那么也可以在这里设置
}

/*******************************************************************************
* 函数名  : W5500_Interrupt_Process
* 描述    : W5500中断处理程序框架
* 输入    : 无
* 输出    : 无
* 返回值  : 无
* 说明    : 无
*******************************************************************************/
void W5500_Interrupt_Process(void)
{
	unsigned char i, j;

IntDispose:

	i = Read_W5500_1Byte(SIR); //读取端口中断标志寄存器	
	if((i & S0_INT) == S0_INT) //Socket0事件处理 
	{
		j = Read_W5500_SOCK_1Byte(0, Sn_IR); //读取Socket0中断标志寄存器
		Write_W5500_SOCK_1Byte(0, Sn_IR, j);
		if(j & IR_CON) //在TCP模式下,Socket0成功连接 
		{
			S0_State |= S_CONN; //网络连接状态0x02,端口完成连接，可以正常传输数据
		}
		if(j & IR_DISCON) //在TCP模式下Socket断开连接处理
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE); //关闭端口,等待重新打开连接 
			Socket_Init(0);		//指定Socket(0~7)初始化,初始化端口0
			S0_State = 0; //网络连接状态0x00,端口连接失败
		}
		if(j & IR_SEND_OK) //Socket0数据发送完成,可以再次启动S_tx_process()函数发送数据 
		{
			S0_Data |= S_TRANSMITOK; //端口发送一个数据包完成 
		}
		if(j & IR_RECV) //Socket接收到数据,可以启动S_rx_process()函数 
		{
			S0_Data |= S_RECEIVE; //端口接收到一个数据包
		}
		if(j & IR_TIMEOUT) //Socket连接或数据传输超时处理 
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE); // 关闭端口,等待重新打开连接 			
			S0_State = 0; //网络连接状态0x00,端口连接失败
		}
	}

	if(Read_W5500_1Byte(SIR) != 0) 
		goto IntDispose;
}
