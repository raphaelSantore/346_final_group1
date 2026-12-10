#include "UART.h"
#include "config.h"

/* USART2 on PA2 (TX) / PA3 (RX), AF7, to the ST-Link virtual COM port. 8N1.
 * RX: ISR builds one line. TX: ring buffer drained by the TXE interrupt, so a
 * telemetry line never blocks the main loop. */

static volatile char     rx_line[CMD_BUF_LEN];
static volatile uint32_t rx_len = 0;
static volatile uint8_t  rx_ready = 0;

static volatile char     tx_buf[TX_BUF_LEN];
static volatile uint32_t tx_head = 0, tx_tail = 0;

void UART2_Init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    RCC->CCIPR     = (RCC->CCIPR & ~RCC_CCIPR_USART2SEL) | RCC_CCIPR_USART2SEL_0;   /* SYSCLK */

    GPIOA->MODER   = (GPIOA->MODER & ~((3UL << 4) | (3UL << 6))) | (2UL << 4) | (2UL << 6);
    GPIOA->AFR[0]  = (GPIOA->AFR[0] & ~((0xFUL << 8) | (0xFUL << 12))) | (7UL << 8) | (7UL << 12);
    GPIOA->OSPEEDR |= (3UL << 4) | (3UL << 6);
    GPIOA->PUPDR   = (GPIOA->PUPDR & ~((3UL << 4) | (3UL << 6))) | (1UL << 6);    /* pull-up on RX */
    GPIOA->OTYPER &= ~((1UL << 2) | (1UL << 3));

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->BRR = (CPU_HZ + UART_BAUD / 2U) / UART_BAUD;     /* 174 -> 459770 baud, -0.2 % */
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    while ((USART2->ISR & USART_ISR_TEACK) == 0U) { }
    while ((USART2->ISR & USART_ISR_REACK) == 0U) { }

    NVIC_SetPriority(USART2_IRQn, PRIO_UART);
    NVIC_EnableIRQ(USART2_IRQn);
}

uint32_t UART_TxFree(void)
{
    return (TX_BUF_LEN - 1U) - ((tx_head - tx_tail + TX_BUF_LEN) % TX_BUF_LEN);
}

void UART_Write(const char *s)
{
    while (*s) {
        uint32_t next = (tx_head + 1U) % TX_BUF_LEN;
        while (next == tx_tail) { }               /* full: the ISR is draining it */
        tx_buf[tx_head] = *s++;
        tx_head = next;
        USART2->CR1 |= USART_CR1_TXEIE;
    }
}

int UART_GetLine(char *dst, uint32_t size)
{
    uint32_t i;
    if (!rx_ready) return 0;
    for (i = 0; i + 1U < size && rx_line[i] != 0; i++) dst[i] = rx_line[i];
    dst[i] = 0;
    rx_ready = 0U;
    return 1;
}

void USART2_IRQHandler(void)
{
    uint32_t isr = USART2->ISR;

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;

    if (isr & USART_ISR_RXNE) {
        char c = (char)(USART2->RDR & 0xFFU);
        if (!rx_ready) {                           /* a line is waiting: drop bytes until parsed */
            if (c == '\r' || c == '\n') {
                if (rx_len > 0U) { rx_line[rx_len] = 0; rx_len = 0U; rx_ready = 1U; }
            } else if ((c == '\b' || c == 0x7F)) {
                if (rx_len > 0U) rx_len--;
            } else if (rx_len < CMD_BUF_LEN - 1U) {
                rx_line[rx_len++] = c;
            }
        }
    }

    if ((USART2->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE)) {
        if (tx_tail != tx_head) {
            USART2->TDR = (uint8_t)tx_buf[tx_tail];
            tx_tail = (tx_tail + 1U) % TX_BUF_LEN;
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}
