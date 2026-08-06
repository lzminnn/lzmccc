#ifndef __BSP_PERIODIC_WORK_H
#define __BSP_PERIODIC_WORK_H

#include "stm32h7xx.h"

void PeriodicWork_Init(void);
void PeriodicWork_OnControlTick(void);
uint8_t PeriodicWork_TakeHmiDue(void);
uint8_t PeriodicWork_TakeLogDue(void);
uint8_t PeriodicWork_TakeDebugDue(void);
uint32_t PeriodicWork_GetTimeMs(void);

#endif
