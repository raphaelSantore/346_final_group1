#include "stm32l476xx.h"
#include "config.h"
#include "encoder.h"

/* TIM2 encoder interface, x4 (SMS = 011). PA0 = TIM2_CH1 (A), PA1 = TIM2_CH2 (B), AF1.
 * The counter runs in hardware, no interrupt ever touches it. 32-bit, read as signed. */
void Encoder_Init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;

    GPIOA->MODER  = (GPIOA->MODER & ~(0xFUL)) | (0xAUL);          /* PA0, PA1 alternate */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFFUL)) | (0x11UL);       /* AF1 */
    GPIOA->PUPDR  = (GPIOA->PUPDR & ~(0xFUL)) | (0x5UL);          /* weak pull-ups, encoder is push-pull */

    TIM2->CR1   = 0U;
    TIM2->SMCR  = (3UL << 0U);                       /* encoder mode 3: count both edges of both */
    TIM2->CCMR1 = (1UL << 0U) | (1UL << 8U)
                | ((uint32_t)ENC_FILTER << 4U)
                | ((uint32_t)ENC_FILTER << 12U);
    TIM2->CCER  = ENC_INVERT ? TIM_CCER_CC1P : 0U;                 /* polarity flip reverses the count */
    TIM2->PSC   = 0U;
    TIM2->ARR   = 0xFFFFFFFFUL;
    TIM2->CNT   = 0U;
    TIM2->CR1   = TIM_CR1_CEN;
}
