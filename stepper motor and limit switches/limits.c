#include "stm32l476xx.h"
#include "config.h"
#include "stepper.h"
#include "limits.h"

void Limits_Init(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    GPIOC->MODER &= ~((3UL << (2U * HOME_PIN)) | (3UL << (2U * FAR_PIN)));
    GPIOC->PUPDR &= ~((3UL << (2U * HOME_PIN)) | (3UL << (2U * FAR_PIN)));
    GPIOC->PUPDR |=  ((1UL << (2U * HOME_PIN)) | (1UL << (2U * FAR_PIN)));

    SYSCFG->EXTICR[0] &= ~(0xFFUL);
    SYSCFG->EXTICR[0] |=  (2UL << 0) | (2UL << 4);

    EXTI->IMR1  |=  (1UL << HOME_PIN) | (1UL << FAR_PIN);
    EXTI->RTSR1 |=  (1UL << HOME_PIN) | (1UL << FAR_PIN);
    EXTI->FTSR1 &= ~((1UL << HOME_PIN) | (1UL << FAR_PIN));
    EXTI->PR1    =  (1UL << HOME_PIN) | (1UL << FAR_PIN);

    NVIC_SetPriority(EXTI0_IRQn, 0U);
    NVIC_SetPriority(EXTI1_IRQn, 0U);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

uint8_t Limit_HomeTripped(void) {
    return (uint8_t)((GPIOC->IDR >> HOME_PIN) & 1U);
}

uint8_t Limit_FarTripped(void) {
    return (uint8_t)((GPIOC->IDR >> FAR_PIN) & 1U);
}

void EXTI0_IRQHandler(void) {
    state_t was = state;

    EXTI->PR1 = (1UL << HOME_PIN);
    Stepper_StopNow();

    if (was == HOMING) {
        Stepper_SetHomed();
    } else {
        state = FAULT;
    }
}

void EXTI1_IRQHandler(void) {
    EXTI->PR1 = (1UL << FAR_PIN);
    Stepper_StopNow();
    state = FAULT;
}