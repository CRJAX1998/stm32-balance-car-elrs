/* ELRS.h */
#ifndef __ELRS_H
#define __ELRS_H
#include "stm32f10x.h"

extern volatile uint16_t ELRS_Ch[16];        //16个通道，172~1811
extern volatile uint16_t ELRS_Timeout;  //多少ms没收到有效帧
extern volatile uint8_t  ELRS_Lost;     //1=丢信号

void ELRS_Init(void);
#endif
