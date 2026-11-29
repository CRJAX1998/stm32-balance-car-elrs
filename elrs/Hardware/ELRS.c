/* ELRS.c —— CRSF 协议，USART1 / PA10 / 420000 8N1 */
#include "ELRS.h"

volatile uint16_t ELRS_Ch[16];
volatile uint16_t ELRS_Timeout = 0;
volatile uint8_t  ELRS_Lost = 1;

static uint8_t RxBuf[32], RxLen, RxIndex, RxState;

static uint8_t CRC8(uint8_t crc, uint8_t data)   //CRC8 DVB-S2, 多项式0xD5
{
	uint8_t i;
	crc ^= data;
	for (i = 0; i < 8; i++)
	{
		if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0xD5);
		else            crc <<= 1;
	}
	return crc;
}

void ELRS_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;          //PA10 = USART1_RX
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = 420000;        //CRSF 固定 420k
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx;
	USART_Init(USART1, &USART_InitStructure);

	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	USART_Cmd(USART1, ENABLE);

	/*接收中断用最高抢占优先级，避免被1ms定时中断打断而丢字节*/
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

void USART1_IRQHandler(void)
{
	uint8_t dat, i, crc;
	uint8_t *b;

	if (USART_GetITStatus(USART1, USART_IT_RXNE) == RESET) return;
	dat = USART_ReceiveData(USART1);

	if (RxState == 0)                          //等帧头 0xC8/0xEE
	{
		if (dat == 0xC8 || dat == 0xEE) RxState = 1;
	}
	else if (RxState == 1)                     //长度
	{
		if (dat >= 2 && dat <= sizeof(RxBuf)) {RxLen = dat; RxIndex = 0; RxState = 2;}
		else RxState = 0;
	}
	else
	{
		if (RxIndex < sizeof(RxBuf)) RxBuf[RxIndex++] = dat;
		if (RxIndex >= RxLen)                  //收完一帧
		{
			RxState = 0;
			crc = 0;
			for (i = 0; i < (uint8_t)(RxLen - 1); i++) crc = CRC8(crc, RxBuf[i]);

			/*类型0x16=RC通道，长度24：type+22字节通道+CRC*/
			if (crc == RxBuf[RxLen - 1] && RxBuf[0] == 0x16 && RxLen == 24)
			{
				b = &RxBuf[1];
				ELRS_Ch[0]  = (b[0]      | b[1] << 8) & 0x07FF;
				ELRS_Ch[1]  = (b[1] >> 3 | b[2] << 5) & 0x07FF;
				ELRS_Ch[2]  = (b[2] >> 6 | b[3] << 2 | b[4] << 10) & 0x07FF;
				ELRS_Ch[3]  = (b[4] >> 1 | b[5] << 7) & 0x07FF;
				ELRS_Ch[4]  = (b[5] >> 4 | b[6] << 4) & 0x07FF;
				ELRS_Ch[5]  = (b[6] >> 7 | b[7] << 1 | b[8] << 9) & 0x07FF;
				ELRS_Ch[6]  = (b[8] >> 2 | b[9] << 6) & 0x07FF;
				ELRS_Ch[7]  = (b[9] >> 5 | b[10] << 3) & 0x07FF;
				ELRS_Ch[8]  = (b[11]     | b[12] << 8) & 0x07FF;
				ELRS_Ch[9]  = (b[12] >> 3 | b[13] << 5) & 0x07FF;
				ELRS_Ch[10] = (b[13] >> 6 | b[14] << 2 | b[15] << 10) & 0x07FF;
				ELRS_Ch[11] = (b[15] >> 1 | b[16] << 7) & 0x07FF;
				ELRS_Ch[12] = (b[16] >> 4 | b[17] << 4) & 0x07FF;
				ELRS_Ch[13] = (b[17] >> 7 | b[18] << 1 | b[19] << 9) & 0x07FF;
				ELRS_Ch[14] = (b[19] >> 2 | b[20] << 6) & 0x07FF;
				ELRS_Ch[15] = (b[20] >> 5 | b[21] << 3) & 0x07FF;

				ELRS_Timeout = 0;
				ELRS_Lost = 0;
			}
		}
	}
}
