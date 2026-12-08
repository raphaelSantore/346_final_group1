#include "UART.h"
#include "config.h"

void UART2_Init(void)
{
    /* Enable GPIOA and USART2 clocks */
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;

    /* Select SYSCLK (80 MHz) as USART2 clock source */
    RCC->CCIPR &= ~RCC_CCIPR_USART2SEL;
    RCC->CCIPR |=  RCC_CCIPR_USART2SEL_0;

    /* PA2 = USART2_TX, PA3 = USART2_RX (AF7, High Speed, Push-Pull, Pull-Up) */
    GPIOA->MODER   &= ~((3UL << (2U * 2U)) | (3UL << (2U * 3U)));
    GPIOA->MODER   |=  ((2UL << (2U * 2U)) | (2UL << (2U * 3U)));
    GPIOA->AFR[0]  &= ~((0xFUL << (4U * 2U)) | (0xFUL << (4U * 3U)));
    GPIOA->AFR[0]  |=  ((7UL << (4U * 2U)) | (7UL << (4U * 3U)));
    GPIOA->OSPEEDR |=  ((3UL << (2U * 2U)) | (3UL << (2U * 3U)));
    GPIOA->PUPDR   &= ~((3UL << (2U * 2U)) | (3UL << (2U * 3U)));
    GPIOA->PUPDR   |=  ((1UL << (2U * 2U)) | (1UL << (2U * 3U)));
    GPIOA->OTYPER  &= ~((1UL << 2U) | (1UL << 3U));

    /* 8N1, oversampling by 16, baud = UART_BAUD (460800) */
    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~(USART_CR1_M | USART_CR1_PCE | USART_CR1_OVER8);
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR  = (CPU_HZ + (UART_BAUD / 2U)) / UART_BAUD;

    USART2->CR1 |= (USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE);
    USART2->CR1 |= USART_CR1_UE;

    while ((USART2->ISR & USART_ISR_TEACK) == 0U) { }
    while ((USART2->ISR & USART_ISR_REACK) == 0U) { }

    /* Priority 3: below Limits (0) and Step Timer TIM3 (1) */
    NVIC_SetPriority(USART2_IRQn, 3U);
    NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_WriteString(const char *str)
{
    while (*str != '\0') {
        while ((USART2->ISR & USART_ISR_TXE) == 0U) { }
        USART2->TDR = (uint8_t)(*str++);
    }
    while ((USART2->ISR & USART_ISR_TC) == 0U) { }
}