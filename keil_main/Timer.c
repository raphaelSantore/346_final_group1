#include "stm32l476xx.h"
#include "Timer.h"

#define STEPPER_PIN 6
#define ENCODER_PIN1 1
#define ENCODER_PIN2 2

static volatile uint32_t sample_time;
static volatile uint32_t sample_number;

// TIM3: Hardware STEP signal on PA6 (AF2).
void TIM3_Init(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;

    GPIOA->MODER &= ~(3UL<<2*STEPPER_PIN);
    GPIOA->MODER |= 2UL<<2*STEPPER_PIN;
    GPIOA->AFR[0] &= ~(15UL<<4*STEPPER_PIN);
    GPIOA->AFR[0] |= 2UL<<4*STEPPER_PIN;
    GPIOA->OTYPER &= ~(1UL<<STEPPER_PIN);
    GPIOA->PUPDR &= ~(3UL<<2*STEPPER_PIN);

    TIM3->PSC = 79;
    TIM3->ARR = 999;

    TIM3->CCMR1 |=0UL;
    TIM3->CCMR1 &= ~(15UL<<4);
    TIM3->CCMR1 |= 6UL<<4;
    TIM3->CCMR1 |= 1UL<<3;

    TIM3->CCR1 = 500;

    TIM3->CR1 |= 1UL<<7;
    TIM3->CR1 &= ~(3UL<<5);
    TIM3->CR1 &= ~(0UL<<4);
    TIM3->CR1 &= ~(0UL<<0);

    TIM3->EGR = 1;

    TIM3->SR &= ~(0UL<<0);

    TIM3->CCER &= ~(3UL<<0);

}

void TIM3_Start(void) {
    TIM3->CNT = 0;
    TIM3->
}

void TIM5_Init(void) {

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM5EN;
    
    TIM5->PSC = 79;
    TIM5->ARR = 0xFFFFFFFF;

    TIM5->CNT = 0;

    TIM5->EGR = ~(1UL<<0);

    TIM5->CR1 = ~(1UL<<0);
}

void TIM6_Init(void) {

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM6EN;

    TIM6->PSC = 79;
    TIM6->ARR = 4999;

    TIM6->EGR = 1UL<<0;

    TIM6->SR &= ~1UL<<0;

    TIM6->DIER |= 1UL<<0;

    NVIC_EnableIRQ(TIM6_DAC_IRQn);

    TIM6->CR1 |= 1UL;
}

void TIM6_DAC_IRQHandler(void) {
    
    TIM6->DIER &= ~1UL;
    sample_number++;
}

void TIM2_Init(void) {

    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;     

    GPIOA->MODER &= ~(3UL<<2*ENCODER_PIN1);
    GPIOA->MODER |= 2UL<<2*ENCODER_PIN1;
    GPIOA->AFR[0] &= ~(7UL<<4*ENCODER_PIN1);
    GPIOA->AFR[0] |= 2UL<<4*ENCODER_PIN1;

    GPIOA->MODER &= ~(3UL<<2*ENCODER_PIN2);
    GPIOA->MODER |= 2UL<<2*ENCODER_PIN2;
    GPIOA->AFR[0] &= ~(7UL<<4*ENCODER_PIN2);
    GPIOA->AFR[0] |= 2UL<<4*ENCODER_PIN2;
    
    TIM2->PSC = 0;
    TIM2->ARR = 0xFFFFFFFF;

    TIM2->CCMR1 &= ~1UL;
    TIM2->CCMR1 |= 1UL;

    TIM2->CCMR2 &= ~1UL;
    TIM2->CCMR2 != 1UL;


}


