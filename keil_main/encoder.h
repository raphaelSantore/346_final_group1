#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include "stm32l476xx.h"

void Encoder_Init(void);

/* signed count since home, read straight from the hardware counter */
static inline int32_t Encoder_Count(void) { return (int32_t)TIM2->CNT; }
static inline void    Encoder_Zero(void)  { TIM2->CNT = 0U; }

#endif
