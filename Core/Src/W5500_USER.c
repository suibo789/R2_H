


#include "stm32f4xx.h"
#include "W5500.h"
#include <string.h>
#include "rc.h"

unsigned int Timer2_Counter = 0;
unsigned int W5500_Send_Delay_Counter = 0;


TIM_HandleTypeDef htim2;


extern void Error_Handler(void);

#define NET_CTRL_SOF1                0xA5U
#define NET_CTRL_SOF2                0x5AU
#define NET_CTRL_FRAME_TYPE_CHANNELS 0x01U
#define NET_CTRL_CHANNEL_COUNT       10U
#define NET_CTRL_PAYLOAD_LEN         (2U + NET_CTRL_CHANNEL_COUNT * 2U) /* seq + ch[10] */
#define NET_CTRL_FRAME_LEN           (2U + 1U + 1U + NET_CTRL_PAYLOAD_LEN + 2U)
#define NET_CTRL_STREAM_BUF_SIZE     512U

static uint8_t net_ctrl_stream_buf[NET_CTRL_STREAM_BUF_SIZE];
static uint16_t net_ctrl_stream_len = 0U;
static volatile uint32_t net_ctrl_rx_bytes = 0U;
static volatile uint32_t net_ctrl_frame_ok = 0U;
static volatile uint32_t net_ctrl_frame_crc_err = 0U;
static volatile uint32_t net_ctrl_frame_format_err = 0U;

static uint16_t NetCtrl_ReadLe16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

static int16_t NetCtrl_ReadLeS16(const uint8_t *p)
{
    return (int16_t)NetCtrl_ReadLe16(p);
}

static uint16_t NetCtrl_Crc16Ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;

    for (i = 0U; i < len; i++) {
        uint8_t bit;
        crc ^= (uint16_t)data[i] << 8U;
        for (bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc <<= 1U;
            }
        }
    }

    return crc;
}

static void NetCtrl_StreamConsume(uint16_t size)
{
    if (size >= net_ctrl_stream_len) {
        net_ctrl_stream_len = 0U;
        return;
    }

    memmove(net_ctrl_stream_buf, &net_ctrl_stream_buf[size], net_ctrl_stream_len - size);
    net_ctrl_stream_len = (uint16_t)(net_ctrl_stream_len - size);
}

static void NetCtrl_StreamPush(const uint8_t *data, uint16_t size)
{
    if ((data == NULL) || (size == 0U)) {
        return;
    }

    if (size > NET_CTRL_STREAM_BUF_SIZE) {
        data += (size - NET_CTRL_STREAM_BUF_SIZE);
        size = NET_CTRL_STREAM_BUF_SIZE;
    }

    if ((net_ctrl_stream_len + size) > NET_CTRL_STREAM_BUF_SIZE) {
        uint16_t drop = (uint16_t)(net_ctrl_stream_len + size - NET_CTRL_STREAM_BUF_SIZE);
        memmove(net_ctrl_stream_buf, &net_ctrl_stream_buf[drop], net_ctrl_stream_len - drop);
        net_ctrl_stream_len = (uint16_t)(net_ctrl_stream_len - drop);
    }

    memcpy(&net_ctrl_stream_buf[net_ctrl_stream_len], data, size);
    net_ctrl_stream_len = (uint16_t)(net_ctrl_stream_len + size);
    net_ctrl_rx_bytes += (uint32_t)size;
}

static void NetCtrl_ParseFrames(void)
{
    while (net_ctrl_stream_len >= 4U) {
        uint16_t head = 0U;
        uint8_t payload_len;
        uint16_t frame_len;
        uint16_t calc_crc;
        uint16_t recv_crc;
        int16_t channels[NET_CTRL_CHANNEL_COUNT];
        uint8_t i;
        const uint8_t *payload;

        while ((head + 1U) < net_ctrl_stream_len) {
            if ((net_ctrl_stream_buf[head] == NET_CTRL_SOF1) &&
                (net_ctrl_stream_buf[head + 1U] == NET_CTRL_SOF2)) {
                break;
            }
            head++;
        }

        if ((head + 1U) >= net_ctrl_stream_len) {
            if ((net_ctrl_stream_len > 0U) &&
                (net_ctrl_stream_buf[net_ctrl_stream_len - 1U] == NET_CTRL_SOF1)) {
                net_ctrl_stream_buf[0] = NET_CTRL_SOF1;
                net_ctrl_stream_len = 1U;
            } else {
                net_ctrl_stream_len = 0U;
            }
            break;
        }

        if (head > 0U) {
            NetCtrl_StreamConsume(head);
            continue;
        }

        if (net_ctrl_stream_len < NET_CTRL_FRAME_LEN) {
            break;
        }

        payload_len = net_ctrl_stream_buf[2];
        if ((payload_len != NET_CTRL_PAYLOAD_LEN) ||
            (net_ctrl_stream_buf[3] != NET_CTRL_FRAME_TYPE_CHANNELS)) {
            net_ctrl_frame_format_err++;
            NetCtrl_StreamConsume(1U);
            continue;
        }

        frame_len = (uint16_t)(2U + 1U + 1U + payload_len + 2U);
        if (net_ctrl_stream_len < frame_len) {
            break;
        }

        calc_crc = NetCtrl_Crc16Ccitt(&net_ctrl_stream_buf[2], (uint16_t)(2U + payload_len));
        recv_crc = NetCtrl_ReadLe16(&net_ctrl_stream_buf[frame_len - 2U]);
        if (calc_crc != recv_crc) {
            net_ctrl_frame_crc_err++;
            NetCtrl_StreamConsume(1U);
            continue;
        }

        payload = &net_ctrl_stream_buf[4];
        for (i = 0U; i < NET_CTRL_CHANNEL_COUNT; i++) {
            channels[i] = NetCtrl_ReadLeS16(&payload[2U + i * 2U]);
        }

        RC_NetControl_UpdateChannels(channels, NET_CTRL_CHANNEL_COUNT);
        net_ctrl_frame_ok++;
        NetCtrl_StreamConsume(frame_len);
    }
}

void NetCtrl_GetDebugCounters(uint32_t *rx_bytes,
                              uint32_t *frame_ok,
                              uint32_t *frame_crc_err,
                              uint32_t *frame_format_err)
{
    if (rx_bytes != NULL) {
        *rx_bytes = net_ctrl_rx_bytes;
    }
    if (frame_ok != NULL) {
        *frame_ok = net_ctrl_frame_ok;
    }
    if (frame_crc_err != NULL) {
        *frame_crc_err = net_ctrl_frame_crc_err;
    }
    if (frame_format_err != NULL) {
        *frame_format_err = net_ctrl_frame_format_err;
    }
}








void NVIC_Configuration(void)
{
//    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
//    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}








void Timer2_Init_Config(void)
{
//    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
//    

//    
//    htim2.Instance = TIM2;
//    htim2.Init.Prescaler = 8399;  // 84MHz/8400 = 10kHz
//    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;

//    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
//    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
//    
//    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
//        Error_Handler();
//    }
//    

//    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
//    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
//        Error_Handler();
//    }
//    

//    HAL_TIM_Base_Start_IT(&htim2);

	HAL_TIM_Base_Start_IT(&htim2);

}








void System_Initialization(void)
{


    SPI_Configuration();
    Timer2_Init_Config();
    W5500_GPIO_Configuration();
}








void Delay(unsigned int d)
{
    HAL_Delay(d);
}








void W5500_Initialization(void)
{
    if (W5500_Present == FALSE) {
        return;
    }

	W5500_Init();
	/* TCP server mode does not depend on gateway detection.
	   Always initialize socket parameters (especially local port). */
	Socket_Init(0);
}















void Load_Net_Parameters_Client(void)
{
	Gateway_IP[0] = 192;
	Gateway_IP[1] = 168;
	Gateway_IP[2] = 1;
	Gateway_IP[3] = 1;

	Sub_Mask[0] = 255;
	Sub_Mask[1] = 255;
	Sub_Mask[2] = 255;
	Sub_Mask[3] = 0;

	Phy_Addr[0] = 0x0c;
	Phy_Addr[1] = 0x29;
	Phy_Addr[2] = 0xab;
	Phy_Addr[3] = 0x7c;
	Phy_Addr[4] = 0x00;
	Phy_Addr[5] = 0x01;

	IP_Addr[0] = 192;
	IP_Addr[1] = 168;
	IP_Addr[2] = 1;
	IP_Addr[3] = 199;

	S0_Port[0] = 0x13;
	S0_Port[1] = 0x88;

	S0_DIP[0] = 192;
	S0_DIP[1] = 168;
	S0_DIP[2] = 1;
	S0_DIP[3] = 190;
	
	S0_DPort[0] = 0x17;
	S0_DPort[1] = 0x70;

	S0_Mode = TCP_CLIENT;
}













void Load_Net_Parameters_Server(void)
{
	Gateway_IP[0] = 192;
	Gateway_IP[1] = 168;
	Gateway_IP[2] = 1;
	Gateway_IP[3] = 1;

	Sub_Mask[0] = 255;
	Sub_Mask[1] = 255;
	Sub_Mask[2] = 255;
	Sub_Mask[3] = 0;

	Phy_Addr[0] = 0x0c;
	Phy_Addr[1] = 0x29;
	Phy_Addr[2] = 0xab;
	Phy_Addr[3] = 0x7c;
	Phy_Addr[4] = 0x00;
	Phy_Addr[5] = 0x01;

	IP_Addr[0] = 192;
	IP_Addr[1] = 168;
	IP_Addr[2] = 1;
	IP_Addr[3] = 199;

	S0_Port[0] = 0x13;
	S0_Port[1] = 0x88;

	S0_Mode = TCP_SERVER;
}













void Load_Net_Parameters_UDP(void)
{
	Gateway_IP[0] = 192;
	Gateway_IP[1] = 168;
	Gateway_IP[2] = 1;
	Gateway_IP[3] = 1;

	Sub_Mask[0] = 255;
	Sub_Mask[1] = 255;
	Sub_Mask[2] = 255;
	Sub_Mask[3] = 0;

	Phy_Addr[0] = 0x0c;
	Phy_Addr[1] = 0x29;
	Phy_Addr[2] = 0xab;
	Phy_Addr[3] = 0x7c;
	Phy_Addr[4] = 0x00;
	Phy_Addr[5] = 0x01;

	IP_Addr[0] = 192;
	IP_Addr[1] = 168;
	IP_Addr[2] = 1;
	IP_Addr[3] = 199;

	S0_Port[0] = 0x13;
	S0_Port[1] = 0x88;
	
	UDP_DIPR[0] = 192;
	UDP_DIPR[1] = 168;
	UDP_DIPR[2] = 1;
	UDP_DIPR[3] = 190;

	UDP_DPORT[0] = 0x17;
	UDP_DPORT[1] = 0x70;

	S0_Mode = UDP_MODE;
}









void W5500_Socket_Set(void)
{
	/* If PHY link is down, keep socket closed and wait for cable/link recovery. */
	if ((Read_W5500_1Byte(PHYCFGR) & LINK) == 0U)
	{
		if (S0_State != 0U)
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			S0_State = 0U;
		}
		return;
	}

	/* TCP server self-healing:
	   if socket state drifts away from LISTEN/ESTABLISHED, force reopen. */
	if (S0_Mode == TCP_SERVER)
	{
		unsigned char sr = Read_W5500_SOCK_1Byte(0, Sn_SR);
		if ((sr == SOCK_CLOSED) ||
		    (sr == SOCK_CLOSE_WAIT) ||
		    (sr == SOCK_CLOSING) ||
		    (sr == SOCK_TIME_WAIT) ||
		    (sr == SOCK_LAST_ACK) ||
		    (sr == SOCK_FIN_WAI))
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			Socket_Init(0);
			S0_State = 0;
		}
	}

	if(S0_State == 0)
	{
		if(S0_Mode == TCP_SERVER)
		{
			if(Socket_Listen(0) == TRUE)
				S0_State = S_INIT;
			else
				S0_State = 0;
		}
		else if(S0_Mode==TCP_CLIENT)
		{
			if(Socket_Connect(0) == TRUE)
				S0_State = S_INIT;
			else
				S0_State = 0;
		}
		else
		{
			if(Socket_UDP(0) == TRUE)
				S0_State = S_INIT|S_CONN;
			else
				S0_State = 0;
		}
	}
}











void Process_Socket_Data(SOCKET s)
{
	unsigned short size;
	size = Read_SOCK_Data_Buffer(s, Rx_Buffer);
	if (size == 0U)
	{
		return;
	}

	NetCtrl_StreamPush(Rx_Buffer, (uint16_t)size);
	NetCtrl_ParseFrames();
}

