#ifndef __SBUS_H
#define __SBUS_H

#include "stm32f10x.h"

extern uint16_t SBUS_Ch[16];
extern uint8_t SBUS_Lost;

void SBUS_Init(void);

#endif
