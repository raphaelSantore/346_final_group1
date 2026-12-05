#include "stm32l476xx.h"
#include "SysClock.h"
#include "config.h"
#include "stepper.h"
#include "limits.h"

#define LD2_PIN 5U

static void LD2_Init(void);
static void Blue_Button_Init(void);
static void wait_done(void);

int main(void)
{
    System_Clock_Init();

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN |
                    RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;

    LD2_Init();
    Stepper_Init();
    Limits_Init();
    Blue_Button_Init();

    if (Limit_HomeTripped() || Limit_FarTripped()) {
        state = FAULT;
    } else {
        Stepper_Home();
        wait_done();
    }

    if (state == READY) {
        Stepper_MoveSteps(BACKOFF_STEPS, HOMING_RATE_SPS, AWAY_DIR);
        wait_done();
    }

    while (state == READY) {
        Stepper_MoveTrap(TRAVEL_STEPS, MOVE_VMAX_SPS, MOVE_ACCEL_SPS2, AWAY_DIR);
        wait_done();
        if (state != READY) break;

        Stepper_MoveTrap(TRAVEL_STEPS, MOVE_VMAX_SPS, MOVE_ACCEL_SPS2, HOME_DIR);
        wait_done();
    }

    GPIOA->BSRR = (1UL << LD2_PIN);
    while (1) { }
}

static void wait_done(void)
{
    while (Stepper_Busy()) { }
}

static void LD2_Init(void)
{
    GPIOA->MODER  &= ~(3UL << (2U * LD2_PIN));
    GPIOA->MODER  |=  (1UL << (2U * LD2_PIN));
    GPIOA->BSRR    =  (1UL << (LD2_PIN + 16U));
}

static void Blue_Button_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    GPIOC->MODER &= ~(3UL << (2U * 13U));
    SYSCFG->EXTICR[3] &= ~SYSCFG_EXTICR4_EXTI13;
    SYSCFG->EXTICR[3] |=  SYSCFG_EXTICR4_EXTI13_PC;

    EXTI->IMR1  |=  EXTI_IMR1_IM13;
    EXTI->RTSR1 &= ~EXTI_RTSR1_RT13;
    EXTI->FTSR1 |=  EXTI_FTSR1_FT13;
    EXTI->PR1    =  EXTI_PR1_PIF13;

    NVIC_SetPriority(EXTI15_10_IRQn, 0U);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR1 & EXTI_PR1_PIF13) != 0U) {
        EXTI->PR1 = EXTI_PR1_PIF13;
        Stepper_StopNow();
        state = FAULT;
    }
}