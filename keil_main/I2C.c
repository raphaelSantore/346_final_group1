#include "I2C.h"
#include "config.h"

void I2C1_Init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;

    GPIOB->MODER   = (GPIOB->MODER & ~((3UL << 16) | (3UL << 18))) | (2UL << 16) | (2UL << 18);
    GPIOB->AFR[1]  = (GPIOB->AFR[1] & ~0xFFUL) | 0x44UL;                 /* AF4 on PB8, PB9 */
    GPIOB->OTYPER |= (1UL << 8) | (1UL << 9);                            /* both open-drain */
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~((3UL << 16) | (3UL << 18))) | (2UL << 16) | (2UL << 18);
    GPIOB->PUPDR   = (GPIOB->PUPDR & ~((3UL << 16) | (3UL << 18))) | (1UL << 16) | (1UL << 18);

    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    RCC->CCIPR    &= ~RCC_CCIPR_I2C1SEL;                                  /* PCLK1 = 80 MHz */
    RCC->APB1RSTR1 |=  RCC_APB1RSTR1_I2C1RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_I2C1RST;

    I2C1->CR1     = 0U;
    I2C1->TIMINGR = I2C_TIMING;
    I2C1->CR1     = I2C_CR1_PE;
}

void I2C1_Begin(uint8_t addr, uint32_t n)
{
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    I2C1->CR2 = (((uint32_t)addr << 1) & I2C_CR2_SADD)
              | ((n << 16U) & I2C_CR2_NBYTES)
              | I2C_CR2_AUTOEND | I2C_CR2_START;
}

void I2C1_Recover(void)
{
    I2C1->CR1 &= ~I2C_CR1_PE;           /* software reset of the peripheral */
    while (I2C1->CR1 & I2C_CR1_PE) { }
    I2C1->CR1 |= I2C_CR1_PE;
}

static int wait_flag(uint32_t flag)
{
    uint32_t t0 = TIM5->CNT;
    while ((I2C1->ISR & flag) == 0U) {
        if (I2C1->ISR & I2C_ISR_NACKF) return 0;
        if ((uint32_t)(TIM5->CNT - t0) > I2C_TIMEOUT_US) return 0;
    }
    return 1;
}

int I2C1_WriteBlocking(uint8_t addr, const uint8_t *buf, uint32_t n)
{
    uint32_t i;
    I2C1_Begin(addr, n);
    for (i = 0; i < n; i++) {
        if (!wait_flag(I2C_ISR_TXIS)) { I2C1_Recover(); return -1; }
        I2C1->TXDR = buf[i];
    }
    if (!wait_flag(I2C_ISR_STOPF)) { I2C1_Recover(); return -1; }
    I2C1->ICR = I2C_ICR_STOPCF;
    return 0;
}
