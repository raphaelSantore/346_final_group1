#include "stm32l476xx.h"
#include "config.h"
#include "stepper.h"
#include "limits.h"

/* NC switches to GND with internal pull-ups: closed = LOW, tripped or broken wire = HIGH.
 * EXTI on the rising edge, top priority: the ISR halts STEP itself, no main loop involved. */

#define LIMIT_CONFIRM_READS 8U   /* re-read the pin; a single-sample glitch is ignored */

void Limits_Init(void)
{
#if !LIMITS_INSTALLED
    return;                       /* no switches: pins left alone, EXTI off */
#endif
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    LIMIT_PORT->MODER &= ~((3UL << (2U * HOME_PIN)) | (3UL << (2U * FAR_PIN)));
    LIMIT_PORT->PUPDR  = (LIMIT_PORT->PUPDR & ~((3UL << (2U * HOME_PIN)) | (3UL << (2U * FAR_PIN))))
                       | (1UL << (2U * HOME_PIN)) | (1UL << (2U * FAR_PIN));

    /* EXTICR: port C = 2 */
    SYSCFG->EXTICR[HOME_PIN >> 2] = (SYSCFG->EXTICR[HOME_PIN >> 2] & ~(0xFUL << (4U * (HOME_PIN & 3U))))
                                  | (2UL << (4U * (HOME_PIN & 3U)));
    SYSCFG->EXTICR[FAR_PIN >> 2]  = (SYSCFG->EXTICR[FAR_PIN >> 2] & ~(0xFUL << (4U * (FAR_PIN & 3U))))
                                  | (2UL << (4U * (FAR_PIN & 3U)));

    EXTI->RTSR1 |=  (1UL << HOME_PIN) | (1UL << FAR_PIN);
    EXTI->FTSR1 &= ~((1UL << HOME_PIN) | (1UL << FAR_PIN));
    EXTI->PR1    =  (1UL << HOME_PIN) | (1UL << FAR_PIN);
    EXTI->IMR1  |=  (1UL << HOME_PIN) | (1UL << FAR_PIN);

    NVIC_SetPriority(EXTI0_IRQn, PRIO_LIMIT);
    NVIC_SetPriority(EXTI1_IRQn, PRIO_LIMIT);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

#if LIMITS_INSTALLED
uint8_t Limit_HomeTripped(void) { return (uint8_t)((LIMIT_PORT->IDR >> HOME_PIN) & 1U); }
uint8_t Limit_FarTripped(void)  { return (uint8_t)((LIMIT_PORT->IDR >> FAR_PIN) & 1U); }
#else
uint8_t Limit_HomeTripped(void) { return 0U; }
uint8_t Limit_FarTripped(void)  { return 0U; }
#endif

static uint8_t confirmed(uint32_t pin)
{
    uint32_t i;
    for (i = 0; i < LIMIT_CONFIRM_READS; i++)
        if (((LIMIT_PORT->IDR >> pin) & 1U) == 0U) return 0U;
    return 1U;
}

void EXTI0_IRQHandler(void)
{
    EXTI->PR1 = (1UL << HOME_PIN);
    if (confirmed(HOME_PIN)) Stepper_LimitHit(HOME_PIN);
}

void EXTI1_IRQHandler(void)
{
    EXTI->PR1 = (1UL << FAR_PIN);
    if (confirmed(FAR_PIN)) Stepper_LimitHit(FAR_PIN);
}
