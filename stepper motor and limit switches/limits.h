#ifndef LIMITS_H
#define LIMITS_H

#include <stdint.h>

void Limits_Init(void);
uint8_t Limit_HomeTripped(void);
uint8_t Limit_FarTripped(void);

#endif