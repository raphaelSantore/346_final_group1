#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "stm32l476xx.h"

void     Timebase_Init(void);                 /* TIM5, 1 MHz free-running */
static inline uint32_t Time_Us(void) { return TIM5->CNT; }

void     Telemetry_Init(uint32_t hz);         /* TIM6 sample tick */
int      Telemetry_SetRate(uint32_t hz);      /* 0 = off. <0 on a bad rate */
uint32_t Telemetry_Rate(void);
void     Telemetry_Task(void);                /* main loop: formats queued samples */
uint32_t Telemetry_Dropped(void);

#endif
