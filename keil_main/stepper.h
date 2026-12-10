#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>

/* telemetry states, in spec order */
typedef enum { ST_IDLE, ST_HOMING, ST_ACCEL, ST_CRUISE, ST_DECEL, ST_FAULT } state_t;

extern volatile state_t state;

void        Stepper_Init(void);
void        Stepper_Task(void);              /* main loop: homing backoff and zeroing */

int         Stepper_Home(void);              /* 0 ok, <0 refused */
int         Stepper_MoveTo(int32_t target_steps, float v_sps, float a_sps2);
void        Stepper_Stop(void);              /* decelerate to rest */
void        Stepper_Fault(const char *reason); /* halt now, safe from any ISR */
void        Stepper_ClearFault(void);
int         Stepper_SetHomeHere(void);       /* zero here, homed. 0 ok, -1 moving, -2 far switch open */
void        Stepper_LimitHit(uint32_t pin);  /* called by the limit EXTI */

int         Stepper_SetMicrostep(uint32_t m);
uint32_t    Stepper_Microstep(void);
float       Stepper_StepsPerMm(void);
int32_t     Stepper_CmdSteps(void);          /* commanded position, current microsteps */
uint8_t     Stepper_Busy(void);
uint8_t     Stepper_Homed(void);
const char *Stepper_FaultReason(void);
const char *State_Str(state_t s);

#endif
