#include "SBUS.h"
#include "stm32f10x.h" 

#define SBUS_BUFF_LEN 25
uint8_t SBUS_RxBuf[SBUS_BUFF_LEN];
uint8_t SBUS_Index = 0;
uint16_t SBUS_Ch[16];
uint8_t SBUS_Lost = 0;

void SBUS_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    USART_InitTypeDef USART_InitStruct;
    NVIC_InitTypeDef NVIC_InitStruct;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // PA3 USART2_RX 浮空输入
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    USART_InitStruct.USART_BaudRate = 100000;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStruct);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);

    NVIC_InitStruct.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStruct);
}

void USART2_IRQHandler(void)
{
    uint8_t dat;
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        dat = USART_ReceiveData(USART2);
        // 如果你的接收机SBUS没有硬件反相，打开下面这行
        // dat = ~dat;

        if(dat == 0x0F) // SBUS帧头
        {
            SBUS_Index = 0;
        }
        if(SBUS_Index < SBUS_BUFF_LEN)
        {
            SBUS_RxBuf[SBUS_Index++] = dat;
        }

        if(SBUS_Index == SBUS_BUFF_LEN) // 收完一帧
        {
            SBUS_Ch[0]  = ((SBUS_RxBuf[1] | (SBUS_RxBuf[2] << 8)) & 0x07FF);
            SBUS_Ch[1]  = ((SBUS_RxBuf[2] >> 3 | SBUS_RxBuf[3] <<5) & 0x07FF);
            SBUS_Ch[2]  = ((SBUS_RxBuf[3] >>6 | SBUS_RxBuf[4] <<2 | SBUS_RxBuf[5]<<10) &0x07FF);
            SBUS_Ch[3]  = ((SBUS_RxBuf[5] >>1 | SBUS_RxBuf[6] <<7) &0x07FF);
            SBUS_Ch[4]  = ((SBUS_RxBuf[6] >>4 | SBUS_RxBuf[7] <<4) &0x07FF);
            SBUS_Ch[5]  = ((SBUS_RxBuf[7] >>7 | SBUS_RxBuf[8] <<1 | SBUS_RxBuf[9]<<9) &0x07FF);
            SBUS_Ch[6]  = ((SBUS_RxBuf[9] >>2 | SBUS_RxBuf[10]<<6) &0x07FF);
            SBUS_Ch[7]  = ((SBUS_RxBuf[10]>>5 | SBUS_RxBuf[11]<<3) &0x07FF);
            SBUS_Ch[8]  = ((SBUS_RxBuf[12] | SBUS_RxBuf[13]<<8) &0x07FF);
            SBUS_Ch[9]  = ((SBUS_RxBuf[13]>>3 | SBUS_RxBuf[14]<<5) &0x07FF);
            SBUS_Ch[10] = ((SBUS_RxBuf[14]>>6 | SBUS_RxBuf[15]<<2 | SBUS_RxBuf[16]<<10)&0x07FF);
            SBUS_Ch[11] = ((SBUS_RxBuf[16]>>1 | SBUS_RxBuf[17]<<7) &0x07FF);
            SBUS_Ch[12] = ((SBUS_RxBuf[17]>>4 | SBUS_RxBuf[18]<<4) &0x07FF);
            SBUS_Ch[13] = ((SBUS_RxBuf[18]>>7 | SBUS_RxBuf[19]<<1 | SBUS_RxBuf[20]<<9)&0x07FF);
            SBUS_Ch[14] = ((SBUS_RxBuf[20]>>2 | SBUS_RxBuf[21]<<6) &0x07FF);
            SBUS_Ch[15] = ((SBUS_RxBuf[21]>>5 | SBUS_RxBuf[22]<<3) &0x07FF);

            SBUS_Lost = (SBUS_RxBuf[23] & (1<<2)) ? 1 : 0; //信号丢失标志
            SBUS_Index = 0;
        }
    }
}
