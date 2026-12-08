#ifndef __STM32L4_UART_H
#define __STM32L4_UART_H

#include "stm32l476xx.h"

void UART2_Init(void);
void USART2_WriteString(const char *str);

#endif /* __STM32L4_UART_H */