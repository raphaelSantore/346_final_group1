#ifndef STEPPER_H
#define STEPPER_H
#include <stdint.h>

typedef enum { IDLE, HOMING, READY, RUNNING, ACCEL, CRUISE, DECEL, FAULT } state_t;
extern volatile state_t state;

void Stepper_Init(void);
void Stepper_RunConstant(uint32_t rate_sps, uint8_t dir);
void Stepper_MoveSteps(uint32_t n, uint32_t rate_sps, uint8_t dir);
void Stepper_MoveTrap(uint32_t n, uint32_t vmax_sps, uint32_t accel_sps2, uint8_t dir);
void Stepper_Home(void);
void Stepper_SetHomed(void);
void Stepper_StopNow(void);
uint8_t Stepper_Busy(void);
int32_t Stepper_Position(void);

#endif