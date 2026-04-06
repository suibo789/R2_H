


#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_gpio.h"
#include "W5500.h"	
#include "stdio.h"	

SPI_HandleTypeDef hspi1;

unsigned char Gateway_IP[4];
unsigned char Sub_Mask[4];
unsigned char Phy_Addr[6];
unsigned char IP_Addr[4];

unsigned char S0_Port[2];
unsigned char S0_DIP[4];
unsigned char S0_DPort[2];

unsigned char UDP_DIPR[4];
unsigned char UDP_DPORT[2];

unsigned char S0_Mode = 3;

unsigned char S0_State = 0;

unsigned char S0_Data;

unsigned char Rx_Buffer[2048];
unsigned char Tx_Buffer[2048];

unsigned char W5500_Interrupt;
unsigned char W5500_Present = FALSE;

unsigned char Read_W5500_1Byte(unsigned short reg);

static unsigned char W5500_IsChipPresent(void)
{
    uint8_t ver1 = Read_W5500_1Byte(VERR);
    uint8_t ver2 = Read_W5500_1Byte(VERR);
    return (unsigned char)((ver1 == 0x04U) && (ver2 == 0x04U));
}








void W5500_GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
        __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    
        GPIO_InitStruct.Pin = W5500_RST;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(W5500_RST_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_RESET);
    
        GPIO_InitStruct.Pin = W5500_SCS;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(W5500_SCS_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void SPI_Configuration(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
        GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // SCK, MISO, MOSI
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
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








void SPI1_Send_Byte(unsigned char dat)
{
    HAL_SPI_Transmit(&hspi1, &dat, 1, HAL_MAX_DELAY);
}








void SPI1_Send_Short(unsigned short dat)
{
    unsigned char buffer[2];
    buffer[0] = dat >> 8;
    buffer[1] = dat & 0xFF;
    HAL_SPI_Transmit(&hspi1, buffer, 2, HAL_MAX_DELAY);
}








void Write_W5500_1Byte(unsigned short reg, unsigned char dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);

	SPI1_Send_Short(reg);
	SPI1_Send_Byte(FDM1|RWB_WRITE|COMMON_R);
	SPI1_Send_Byte(dat);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void Write_W5500_2Byte(unsigned short reg, unsigned short dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
		
	SPI1_Send_Short(reg);
	SPI1_Send_Byte(FDM2|RWB_WRITE|COMMON_R);
	SPI1_Send_Short(dat);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void Write_W5500_nByte(unsigned short reg, unsigned char *dat_ptr, unsigned short size)
{
	unsigned short i;

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
		
	SPI1_Send_Short(reg);
	SPI1_Send_Byte(VDM|RWB_WRITE|COMMON_R);

	for(i=0;i<size;i++)
	{
		SPI1_Send_Byte(*dat_ptr++);
	}

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void Write_W5500_SOCK_1Byte(SOCKET s, unsigned short reg, unsigned char dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
		
	SPI1_Send_Short(reg);
	SPI1_Send_Byte(FDM1|RWB_WRITE|(s*0x20+0x08));
	SPI1_Send_Byte(dat);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void Write_W5500_SOCK_2Byte(SOCKET s, unsigned short reg, unsigned short dat)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
			
	SPI1_Send_Short(reg);
	SPI1_Send_Byte(FDM2|RWB_WRITE|(s*0x20+0x08));
	SPI1_Send_Short(dat);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








void Write_W5500_SOCK_4Byte(SOCKET s, unsigned short reg, unsigned char *dat_ptr)
{
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
			
	SPI1_Send_Short(reg);
	SPI1_Send_Byte(FDM4|RWB_WRITE|(s*0x20+0x08));

	SPI1_Send_Byte(*dat_ptr++);
	SPI1_Send_Byte(*dat_ptr++);
	SPI1_Send_Byte(*dat_ptr++);
	SPI1_Send_Byte(*dat_ptr++);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
}








unsigned char Read_W5500_1Byte(unsigned short reg)
{
    unsigned char i;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    

    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM1 | RWB_READ | COMMON_R;
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    

    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}








unsigned char Read_W5500_SOCK_1Byte(SOCKET s, unsigned short reg)
{
    unsigned char i;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    

    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM1 | RWB_READ | (s*0x20+0x08);
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    

    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}








unsigned short Read_W5500_SOCK_2Byte(SOCKET s, unsigned short reg)
{
    unsigned short i = 0;
    uint8_t tx_data[3], rx_data[3];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
    

    tx_data[0] = reg >> 8;
    tx_data[1] = reg & 0xFF;
    tx_data[2] = FDM2 | RWB_READ | (s*0x20+0x08);
    
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 3, HAL_MAX_DELAY);
    

    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i = rx_data[0] << 8;
    

    tx_data[0] = 0x00;
    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 1, HAL_MAX_DELAY);
    i |= rx_data[0];
    
    HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
    return i;
}








unsigned short Read_SOCK_Data_Buffer(SOCKET s, unsigned char *dat_ptr)
{
	unsigned short rx_size;
	unsigned short offset, offset1;
	unsigned short i;
	uint8_t tx_data, rx_data;

	rx_size = Read_W5500_SOCK_2Byte(s, Sn_RX_RSR);
	if (rx_size == 0U) {
		return 0U;
	}
	if (rx_size > 1460U) {
		rx_size = 1460U;
	}

	offset = Read_W5500_SOCK_2Byte(s, Sn_RX_RD);
	offset1 = offset;
	offset &= (S_RX_SIZE - 1U);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);
	SPI1_Send_Short(offset);
	SPI1_Send_Byte(VDM | RWB_READ | (s * 0x20 + 0x18));

	if ((offset + rx_size) < S_RX_SIZE) {
		for (i = 0U; i < rx_size; i++) {
			tx_data = 0x00U;
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr++ = rx_data;
		}
	} else {
		offset = (unsigned short)(S_RX_SIZE - offset);
		for (i = 0U; i < offset; i++) {
			tx_data = 0x00U;
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr++ = rx_data;
		}

		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);
		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);

		SPI1_Send_Short(0x0000U);
		SPI1_Send_Byte(VDM | RWB_READ | (s * 0x20 + 0x18));

		for (; i < rx_size; i++) {
			tx_data = 0x00U;
			HAL_SPI_TransmitReceive(&hspi1, &tx_data, &rx_data, 1, HAL_MAX_DELAY);
			*dat_ptr++ = rx_data;
		}
	}

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);

	offset1 = (unsigned short)(offset1 + rx_size);
	Write_W5500_SOCK_2Byte(s, Sn_RX_RD, offset1);
	Write_W5500_SOCK_1Byte(s, Sn_CR, RECV);
	return rx_size;
}








void Write_SOCK_Data_Buffer(SOCKET s, unsigned char *dat_ptr, unsigned short size)
{
	unsigned short offset, offset1;
	unsigned short i;


	if((Read_W5500_SOCK_1Byte(s, Sn_MR) & 0x0f) != SOCK_UDP)
	{		
		Write_W5500_SOCK_4Byte(s, Sn_DIPR, UDP_DIPR);
		Write_W5500_SOCK_2Byte(s, Sn_DPORTR, UDP_DPORT[0]*256 + UDP_DPORT[1]);
	}

	offset = Read_W5500_SOCK_2Byte(s, Sn_TX_WR);
	offset1 = offset;
	offset &= (S_TX_SIZE-1);

	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);

	SPI1_Send_Short(offset);
	SPI1_Send_Byte(VDM | RWB_WRITE | (s*0x20+0x10));

	if((offset + size) < S_TX_SIZE)
	{
		for(i = 0; i < size; i++)
		{
			SPI1_Send_Byte(*dat_ptr++);
		}
	}
	else
	{
		offset = S_TX_SIZE - offset;
		for(i = 0; i < offset; i++)
		{
			SPI1_Send_Byte(*dat_ptr++);
		}
		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);

		HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_RESET);

		SPI1_Send_Short(0x00);
		SPI1_Send_Byte(VDM | RWB_WRITE | (s*0x20+0x10));

		for(; i < size; i++)
		{
			SPI1_Send_Byte(*dat_ptr++);
		}
	}
	HAL_GPIO_WritePin(W5500_SCS_PORT, W5500_SCS, GPIO_PIN_SET);

	offset1 += size;
	Write_W5500_SOCK_2Byte(s, Sn_TX_WR, offset1);
	Write_W5500_SOCK_1Byte(s, Sn_CR, SEND);
}








void W5500_Hardware_Reset(void)
{
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_RESET);
    Delay(50);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST, GPIO_PIN_SET);
    Delay(200);

        W5500_Present = W5500_IsChipPresent();
    if (W5500_Present == FALSE) {
        printf("W5500 not detected, skip ethernet init.\n");
        return;
    }

    // Wait for link with timeout to avoid blocking boot forever.
    uint32_t timeout = 3000U;
    uint32_t start_time = HAL_GetTick();
    
    while((Read_W5500_1Byte(PHYCFGR) & LINK) == 0U) {
        if (HAL_GetTick() - start_time > timeout) {
            printf("Warning: W5500 link timeout, check cable.\n");
            printf("Continue boot...\n");
            break;
        }
        Delay(10);
    }
    
    if ((Read_W5500_1Byte(PHYCFGR) & LINK) != 0U) {
        printf("W5500 link up.\n");
    }
}
//void W5500_Hardware_Reset(void)
//{

//	Delay(50);

//	Delay(200);

//}








void W5500_Init(void)
{
	uint8_t i = 0;

	Write_W5500_1Byte(MR, RST);
	Delay(10);



	Write_W5500_nByte(GAR, Gateway_IP, 4);
			


	Write_W5500_nByte(SUBR, Sub_Mask, 4);		
	



	Write_W5500_nByte(SHAR, Phy_Addr, 6);		



	Write_W5500_nByte(SIPR, IP_Addr, 4);		
	

	for(i = 0; i < 8; i++)
	{
		Write_W5500_SOCK_1Byte(i, Sn_RXBUF_SIZE, 0x02); //Socket Rx memory size=2k
		Write_W5500_SOCK_1Byte(i, Sn_TXBUF_SIZE, 0x02); //Socket Tx memory size=2k
	}



	Write_W5500_2Byte(RTR, 0x07d0);



	Write_W5500_1Byte(RCR, 8);
}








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


	Write_W5500_SOCK_4Byte(0, Sn_DIPR, ip_adde);
	Write_W5500_SOCK_1Byte(0, Sn_MR, MR_TCP);
	Write_W5500_SOCK_1Byte(0, Sn_CR, OPEN);
	Delay(5);
	
	if(Read_W5500_SOCK_1Byte(0, Sn_SR) != SOCK_INIT)
	{
		Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
		return FALSE;
	}

	Write_W5500_SOCK_1Byte(0, Sn_CR, CONNECT);

    uint32_t start_time = HAL_GetTick();

	do
	{
		uint8_t j = 0;
        uint8_t dhar[6];
        uint8_t all_ff = 1U;
        uint8_t all_00 = 1U;
		j = Read_W5500_SOCK_1Byte(0, Sn_IR); // read Socket0 interrupt register
		if (j != 0U)
			Write_W5500_SOCK_1Byte(0, Sn_IR, j);
		Delay(5);

        if ((HAL_GetTick() - start_time) > 1000U) {
            Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
            return FALSE;
        }

		if((j & IR_TIMEOUT) == IR_TIMEOUT)
		{
			return FALSE;	
		}

                for (uint8_t idx = 0U; idx < 6U; idx++) {
            dhar[idx] = Read_W5500_SOCK_1Byte(0, (uint16_t)(Sn_DHAR + idx));
            if (dhar[idx] != 0xFFU) all_ff = 0U;
            if (dhar[idx] != 0x00U) all_00 = 0U;
        }
        if ((all_ff == 0U) && (all_00 == 0U)) {
            Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
            return TRUE;
        }
	} while(1);
}








void Socket_Init(SOCKET s)
{

	Write_W5500_SOCK_2Byte(0, Sn_MSSR, 1460);
	

	switch(s)
	{
		case 0:

			Write_W5500_SOCK_2Byte(0, Sn_PORT, S0_Port[0]*256 + S0_Port[1]);

			Write_W5500_SOCK_2Byte(0, Sn_DPORTR, S0_DPort[0]*256 + S0_DPort[1]);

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










unsigned char Socket_Connect(SOCKET s)
{
	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_TCP);
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN);
	Delay(5);
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_INIT)
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE);
		return FALSE;
	}
	Write_W5500_SOCK_1Byte(s, Sn_CR, CONNECT);
	return TRUE;
}









unsigned char Socket_Listen(SOCKET s)
{
	/* Ensure local listen port is configured before OPEN/LISTEN. */
	Write_W5500_SOCK_2Byte(s, Sn_PORT, S0_Port[0]*256 + S0_Port[1]);

	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_TCP);
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN);
	Delay(5);
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_INIT)
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE);
		return FALSE;
	}	
	Write_W5500_SOCK_1Byte(s, Sn_CR, LISTEN);
	Delay(5);
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_LISTEN)
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE);
		return FALSE;
	}

	return TRUE;




}









unsigned char Socket_UDP(SOCKET s)
{
	Write_W5500_SOCK_1Byte(s, Sn_MR, MR_UDP);
	Write_W5500_SOCK_1Byte(s, Sn_CR, OPEN);
	Delay(5);
	if(Read_W5500_SOCK_1Byte(s, Sn_SR) != SOCK_UDP)
	{
		Write_W5500_SOCK_1Byte(s, Sn_CR, CLOSE);
		return FALSE;
	}
	else
		return TRUE;




}








void W5500_Interrupt_Process(void)
{
	unsigned char i, j;

IntDispose:

	i = Read_W5500_1Byte(SIR);
	if((i & S0_INT) == S0_INT)
	{
		j = Read_W5500_SOCK_1Byte(0, Sn_IR);
		Write_W5500_SOCK_1Byte(0, Sn_IR, j);
		if(j & IR_CON)
		{
			S0_State |= S_CONN;
		}
		if(j & IR_DISCON)
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			Socket_Init(0);
			S0_State = 0;
		}
		if(j & IR_SEND_OK)
		{
			S0_Data |= S_TRANSMITOK;
		}
		if(j & IR_RECV)
		{
			S0_Data |= S_RECEIVE;
		}
		if(j & IR_TIMEOUT)
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			S0_State = 0;
		}
	}

	if(Read_W5500_1Byte(SIR) != 0) 
		goto IntDispose;
}

