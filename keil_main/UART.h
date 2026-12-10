#ifndef UART_H
#define UART_H

#include <stdint.h>
#include "stm32l476xx.h"

void     UART2_Init(void);
void     UART_Write(const char *s);     /* queues; waits only if the TX ring is full */
uint32_t UART_TxFree(void);
int      UART_GetLine(char *dst, uint32_t size);   /* 1 when a full command line was copied */

#endif
