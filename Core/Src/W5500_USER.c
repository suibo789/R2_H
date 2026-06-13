


#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "W5500.h"
#include <stdio.h>
#include <string.h>
#include "rc.h"

/* 上位机目标航向角（cdeg），由控制线程在 freertos.c 中使用 */
extern volatile int16_t g_host_target_yaw_cdeg;
extern volatile int16_t cylinderSelect;

/*
 * W5500_USER receive pipeline
 * 1) Read bytes from W5500 RX buffer.
 * 2) Append to software stream buffer.
 * 3) Parse custom NET control frames.
 * 4) Publish decoded channels to RC layer.
 *
 * Custom frame format:
 * [0] SOF1(0xA5), [1] SOF2(0x5A), [2] payload_len, [3] frame_type
 * Legacy payload: [4..5] seq + [6..25] ch[10], then crc16.
 * Extended payload(v1): [4..5] seq + [6..25] ch[10] + [26..27] yaw, then crc16.
 * Extended payload(v2): [4..5] seq + [6..25] ch[10] + [26..27] yaw + [28..29] target_yaw, then crc16.
 * Extended payload(v3): [4..5] seq + [6..25] ch[10] + [26..27] yaw + [28..29] target_yaw + [30..31] cylinderSelect, then crc16.
 */

/* Periodic counters used by timer/telemetry paths. */
unsigned int Timer2_Counter = 0;
unsigned int W5500_Send_Delay_Counter = 0;


TIM_HandleTypeDef htim2;


extern void Error_Handler(void);

#define NET_CTRL_SOF1                0xA5U
#define NET_CTRL_SOF2                0x5AU
#define NET_CTRL_FRAME_TYPE_CHANNELS 0x01U
#define NET_CTRL_CHANNEL_COUNT       10U
#define NET_CTRL_PAYLOAD_LEN_LEGACY  (2U + NET_CTRL_CHANNEL_COUNT * 2U)      /* seq + ch[10] */
#define NET_CTRL_PAYLOAD_LEN         (2U + NET_CTRL_CHANNEL_COUNT * 2U + 2U) /* seq + ch[10] + yaw */
#define NET_CTRL_PAYLOAD_LEN_V2      (NET_CTRL_PAYLOAD_LEN + 2U)              /* seq + ch[10] + yaw + target_yaw */
#define NET_CTRL_PAYLOAD_LEN_V3      (NET_CTRL_PAYLOAD_LEN_V2 + 2U)           /* seq + ch[10] + yaw + target_yaw + cylinderSelect */
#define NET_CTRL_YAW_OFFSET          (2U + NET_CTRL_CHANNEL_COUNT * 2U)
#define NET_CTRL_TARGET_YAW_OFFSET   (NET_CTRL_YAW_OFFSET + 2U)
#define NET_CTRL_CYLINDER_SELECT_OFFSET (NET_CTRL_TARGET_YAW_OFFSET + 2U)
#define NET_CTRL_FRAME_LEN_MIN       (2U + 1U + 1U + NET_CTRL_PAYLOAD_LEN_LEGACY + 2U)
#define NET_CTRL_STREAM_BUF_SIZE     512U

/* Stream parser state and debug counters. */
static uint8_t net_ctrl_stream_buf[NET_CTRL_STREAM_BUF_SIZE];
static uint16_t net_ctrl_stream_len = 0U;
static volatile uint32_t net_ctrl_rx_bytes = 0U;
static volatile uint32_t net_ctrl_frame_ok = 0U;
static volatile uint32_t net_ctrl_frame_crc_err = 0U;
static volatile uint32_t net_ctrl_frame_format_err = 0U;
static volatile int16_t net_ctrl_yaw_raw = 0;
static volatile uint32_t net_ctrl_last_update_tick = 0U;
static volatile uint8_t net_ctrl_seen_once = 0U;

/* Read little-endian uint16 from byte pointer. */
static uint16_t NetCtrl_ReadLe16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

/* Read little-endian int16 from byte pointer. */
static int16_t NetCtrl_ReadLeS16(const uint8_t *p)
{
    return (int16_t)NetCtrl_ReadLe16(p);
}

/* CRC16-CCITT (poly 0x1021, init 0xFFFF). */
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

/* Consume parsed/invalid bytes from stream head. */
static void NetCtrl_StreamConsume(uint16_t size)
{
    if (size >= net_ctrl_stream_len) {
        net_ctrl_stream_len = 0U;
        return;
    }

    memmove(net_ctrl_stream_buf, &net_ctrl_stream_buf[size], net_ctrl_stream_len - size);
    net_ctrl_stream_len = (uint16_t)(net_ctrl_stream_len - size);
}

/* Append received bytes into stream buffer with overflow protection. */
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

/*
 * Frame parser:
 * - search SOF
 * - verify type/length
 * - verify CRC
 * - decode payload and publish channels
 */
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

        /* Step 1: find frame head in stream. */
        while ((head + 1U) < net_ctrl_stream_len) {
            if ((net_ctrl_stream_buf[head] == NET_CTRL_SOF1) &&
                (net_ctrl_stream_buf[head + 1U] == NET_CTRL_SOF2)) {
                break;
            }
            head++;
        }

        /* Keep trailing SOF1 for possible split frame, otherwise flush noise. */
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

        /* Drop garbage before SOF. */
        if (head > 0U) {
            NetCtrl_StreamConsume(head);
            continue;
        }

        /* Need full minimum frame length before deep parse. */
        if (net_ctrl_stream_len < NET_CTRL_FRAME_LEN_MIN) {
            break;
        }

        /* Step 2: check fixed payload length and frame type. */
        payload_len = net_ctrl_stream_buf[2];
        if (((payload_len != NET_CTRL_PAYLOAD_LEN_LEGACY) &&
             (payload_len != NET_CTRL_PAYLOAD_LEN) &&
             (payload_len != NET_CTRL_PAYLOAD_LEN_V2) &&
             (payload_len != NET_CTRL_PAYLOAD_LEN_V3)) ||
            (net_ctrl_stream_buf[3] != NET_CTRL_FRAME_TYPE_CHANNELS)) {
            net_ctrl_frame_format_err++;
            NetCtrl_StreamConsume(1U);
            continue;
        }

        frame_len = (uint16_t)(2U + 1U + 1U + payload_len + 2U);
        if (net_ctrl_stream_len < frame_len) {
            break;
        }

        /* Step 3: validate CRC, consume 1 byte and resync on failure. */
        calc_crc = NetCtrl_Crc16Ccitt(&net_ctrl_stream_buf[2], (uint16_t)(2U + payload_len));
        recv_crc = NetCtrl_ReadLe16(&net_ctrl_stream_buf[frame_len - 2U]);
        if (calc_crc != recv_crc) {
            net_ctrl_frame_crc_err++;
            NetCtrl_StreamConsume(1U);
            continue;
        }

        /* Step 4: decode channels and publish to RC layer. */
        payload = &net_ctrl_stream_buf[4];
        for (i = 0U; i < NET_CTRL_CHANNEL_COUNT; i++) {
            channels[i] = NetCtrl_ReadLeS16(&payload[2U + i * 2U]);
        }
        if (payload_len >= NET_CTRL_PAYLOAD_LEN) {
            net_ctrl_yaw_raw = NetCtrl_ReadLeS16(&payload[NET_CTRL_YAW_OFFSET]);
        }
        if (payload_len >= NET_CTRL_PAYLOAD_LEN_V2) {
            g_host_target_yaw_cdeg = NetCtrl_ReadLeS16(&payload[NET_CTRL_TARGET_YAW_OFFSET]);
        } else {
            g_host_target_yaw_cdeg = 0;
        }
        if (payload_len >= NET_CTRL_PAYLOAD_LEN_V3) {
            cylinderSelect = NetCtrl_ReadLeS16(&payload[NET_CTRL_CYLINDER_SELECT_OFFSET]);
        } else {
            cylinderSelect = 0;
        }
        net_ctrl_last_update_tick = HAL_GetTick();
        net_ctrl_seen_once = 1U;

        RC_NetControl_UpdateChannels(channels, NET_CTRL_CHANNEL_COUNT);
        net_ctrl_frame_ok++;
        NetCtrl_StreamConsume(frame_len);
    }
}

int16_t NetCtrl_GetYawRaw(void)
{
    return net_ctrl_yaw_raw;
}

uint32_t NetCtrl_GetAgeMs(void)
{
    if (net_ctrl_seen_once == 0U) {
        return 0xFFFFFFFFU;
    }
    return (uint32_t)(HAL_GetTick() - net_ctrl_last_update_tick);
}

/* Export parser counters for monitor task or serial debug print. */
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








/* Placeholder for IRQ priority setup (currently disabled). */
void NVIC_Configuration(void)
{
//    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
//    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}








/* Start TIM2 base interrupt (configuration is generated elsewhere). */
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








/* Bring up local peripherals required by W5500 stack. */
void System_Initialization(void)
{


    SPI_Configuration();
    Timer2_Init_Config();
    W5500_GPIO_Configuration();
}








/* Wrapper to keep legacy delay call-site API. */
void Delay(unsigned int d)
{
    HAL_Delay(d);
}








/* W5500 software init, safe return if chip is not present. */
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















/* Default network parameters for TCP client mode. */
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
	IP_Addr[2] = 2;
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













/* Default network parameters for TCP server mode. */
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
	IP_Addr[2] = 2;
	IP_Addr[3] = 199;

	S0_Port[0] = 0x13;
	S0_Port[1] = 0x88;

	S0_Mode = TCP_SERVER;
}













/* Default network parameters for UDP mode. */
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
	IP_Addr[2] = 2;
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









/* Maintain socket state machine and auto-recover from disconnect/error states. */
void W5500_Socket_Set(void)
{
	unsigned char sr;
	unsigned char phycfgr;
	static uint32_t s0_wait_conn_tick = 0U;
	static uint8_t s0_last_link = 0xFFU;
	static uint8_t s0_last_sr = 0xFFU;

	phycfgr = Read_W5500_1Byte(PHYCFGR);

	/* If PHY link is down, keep socket closed and wait for cable/link recovery. */
	if ((phycfgr & LINK) == 0U)
	{
		if (s0_last_link != 0U)
		{
			printf("[W5500] 物理链路断开 phy=0x%02X sr=0x%02X\r\n",
			       (unsigned int)phycfgr, (unsigned int)s0_last_sr);
		}
		s0_last_link = 0U;
		s0_last_sr = SOCK_CLOSED;
		if (S0_State != 0U)
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			S0_State = 0U;
		}
		s0_wait_conn_tick = 0U;
		return;
	}
	else if (s0_last_link == 0U)
	{
		printf("[W5500] 物理链路恢复 phy=0x%02X\r\n", (unsigned int)phycfgr);
	}
	s0_last_link = 1U;

	/* Poll actual socket register state and keep S0_State synchronized.
	   This avoids getting stuck in S_INIT (0x01) if IR_CON is missed. */
	sr = Read_W5500_SOCK_1Byte(0, Sn_SR);
	if (sr != s0_last_sr)
	{
		if (sr == SOCK_ESTABLISHED)
		{
			printf("[W5500] TCP连接建立 sr=0x%02X\r\n", (unsigned int)sr);
		}
		else if (sr == SOCK_LISTEN)
		{
			printf("[W5500] 进入监听状态 sr=0x%02X\r\n", (unsigned int)sr);
		}
		else if (sr == SOCK_INIT)
		{
			printf("[W5500] 进入初始化状态 sr=0x%02X\r\n", (unsigned int)sr);
		}
		else if (sr == SOCK_CLOSED)
		{
			printf("[W5500] Socket已关闭 sr=0x%02X\r\n", (unsigned int)sr);
		}
		else if ((sr == SOCK_CLOSE_WAIT) ||
		         (sr == SOCK_CLOSING) ||
		         (sr == SOCK_TIME_WAIT) ||
		         (sr == SOCK_LAST_ACK) ||
		         (sr == SOCK_FIN_WAI) ||
		         (sr == SOCK_SYNSEND) ||
		         (sr == SOCK_SYNRECV))
		{
			printf("[W5500] Socket状态变化 sr=0x%02X\r\n", (unsigned int)sr);
		}
		s0_last_sr = sr;
	}

	if (S0_Mode == TCP_SERVER)
	{
		if (sr == SOCK_ESTABLISHED)
		{
			S0_State = (S_INIT | S_CONN);
			s0_wait_conn_tick = 0U;
		}
		else if ((sr == SOCK_LISTEN) || (sr == SOCK_INIT))
		{
			if (S0_State != S_INIT)
			{
				s0_wait_conn_tick = HAL_GetTick();
			}
			S0_State = S_INIT;
			if ((s0_wait_conn_tick != 0U) &&
			    ((uint32_t)(HAL_GetTick() - s0_wait_conn_tick) > 1500U))
			{
				printf("[W5500] 监听超时，强制重建 socket sr=0x%02X\r\n", (unsigned int)sr);
				Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
				Socket_Init(0);
				S0_State = 0U;
				s0_wait_conn_tick = 0U;
			}
		}
		else if ((sr == SOCK_CLOSED) ||
		         (sr == SOCK_CLOSE_WAIT) ||
		         (sr == SOCK_CLOSING) ||
		         (sr == SOCK_TIME_WAIT) ||
		         (sr == SOCK_LAST_ACK) ||
		         (sr == SOCK_FIN_WAI))
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			Socket_Init(0);
			S0_State = 0U;
			s0_wait_conn_tick = 0U;
		}
	}
	else if (S0_Mode == TCP_CLIENT)
	{
		if (sr == SOCK_ESTABLISHED)
		{
			S0_State = (S_INIT | S_CONN);
			s0_wait_conn_tick = 0U;
		}
		else if ((sr == SOCK_INIT) ||
		         (sr == SOCK_SYNSEND) ||
		         (sr == SOCK_SYNRECV))
		{
			if (S0_State != S_INIT)
			{
				s0_wait_conn_tick = HAL_GetTick();
			}
			S0_State = S_INIT;
			if ((s0_wait_conn_tick != 0U) &&
			    ((uint32_t)(HAL_GetTick() - s0_wait_conn_tick) > 1500U))
			{
				printf("[W5500] 连接超时，强制重建 socket sr=0x%02X\r\n", (unsigned int)sr);
				Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
				Socket_Init(0);
				S0_State = 0U;
				s0_wait_conn_tick = 0U;
			}
		}
		else if ((sr == SOCK_CLOSED) ||
		         (sr == SOCK_CLOSE_WAIT) ||
		         (sr == SOCK_CLOSING) ||
		         (sr == SOCK_TIME_WAIT) ||
		         (sr == SOCK_LAST_ACK) ||
		         (sr == SOCK_FIN_WAI))
		{
			Write_W5500_SOCK_1Byte(0, Sn_CR, CLOSE);
			Socket_Init(0);
			S0_State = 0U;
			s0_wait_conn_tick = 0U;
		}
	}
	else
	{
		if (sr == SOCK_UDP)
		{
			S0_State = (S_INIT | S_CONN);
			s0_wait_conn_tick = 0U;
		}
		else if (sr == SOCK_CLOSED)
		{
			S0_State = 0U;
			s0_wait_conn_tick = 0U;
		}
	}

	if(S0_State == 0)
	{
		if(S0_Mode == TCP_SERVER)
		{
			if(Socket_Listen(0) == TRUE)
			{
				printf("[W5500] 重新打开监听\r\n");
				S0_State = S_INIT;
				s0_wait_conn_tick = HAL_GetTick();
			}
			else
				S0_State = 0;
		}
		else if(S0_Mode==TCP_CLIENT)
		{
			if(Socket_Connect(0) == TRUE)
			{
				printf("[W5500] 重新发起连接\r\n");
				S0_State = S_INIT;
				s0_wait_conn_tick = HAL_GetTick();
			}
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











/*
 * ----------------------------------------------------------------------------
 * 函数名：Process_Socket_Data
 * 作用：
 * 1) 从指定 Socket 的 W5500 接收缓存中，读取“当前已到达的一段字节流”
 * 2) 将这段字节流推入本地流缓冲（net_ctrl_stream_buf）
 * 3) 触发协议解析器做“找帧头 + 长度校验 + CRC校验 + 字段解码”
 *
 * 为什么叫“chunk（一段）”而不是“一帧”：
 * - TCP 是字节流，不保证应用层一帧对应一次读取
 * - 一次读取可能是：半帧 / 一整帧 / 多帧粘在一起
 * - 所以必须先入流缓冲，再由 NetCtrl_ParseFrames() 负责拆包
 *
 * 调用时机：
 * - 由通信任务周期调用（也可能在中断触发条件下进入）
 * - 见 freertos 通信线程中的 Process_Socket_Data(0)
 *
 * 关键约定：
 * - 本函数不直接解析业务字段（如 ch、yaw、target），仅做“搬运+触发解析”
 * - 若本次未读到数据（size==0），立即返回，避免空转
 * ----------------------------------------------------------------------------
 */
void Process_Socket_Data(SOCKET s)
{
	/* size 表示“本次从 W5500 RX 缓冲实际取出的字节数”。
	   注意：它不是协议帧长度，只是一次读取量。 */
	unsigned short size;

	/* 从指定 Socket 读取数据到 Rx_Buffer。
	   - 内部会根据硬件接收指针读走可用字节
	   - 返回 0 表示当前没有新数据可读 */
	size = Read_SOCK_Data_Buffer(s, Rx_Buffer);

	/* 没有新数据：直接退出，等待下一次调度。 */
	if (size == 0U)
	{
		return;
	}

	/* 把本次读到的字节流追加进“协议流缓冲”。
	   这里仅做缓存拼接，不做协议解释。 */
	NetCtrl_StreamPush(Rx_Buffer, (uint16_t)size);

	/* 尝试从流缓冲中解析完整帧：
	   - 找 SOF（帧头）
	   - 校验 payload_len/type
	   - 校验 CRC16
	   - 解析字段并更新全局状态 */
	NetCtrl_ParseFrames();
}
