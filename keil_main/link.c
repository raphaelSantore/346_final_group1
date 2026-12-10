#include "stm32l476xx.h"
#include "config.h"
#include "link.h"
#include "encoder.h"
#include "stepper.h"
#include "fmt.h"

/*
 * Link to P2's board: USART3, PC4 = TX, PC5 = RX, AF7, 115200 8N1, crossed wires.
 * P2 sends POS?\n, P1 answers POS,<t_us>,<enc_counts>,<state>\n.
 * The answer is built inside the RX interrupt (no main loop, no printf), so it
 * leaves within one byte time of the '\n' even during a move or an OLED redraw.
 * Any other line gets ERR 1 unknown command (agreed in P1_P2_interface.md).
 */

static char              line[LINK_LINE_LEN];
static uint32_t          len = 0;
static volatile char     tx[LINK_TX_LEN];
static volatile uint32_t tx_head = 0, tx_tail = 0;
static volatile uint32_t n_req = 0, n_err = 0;

void Link_Init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOCEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART3EN;
    RCC->CCIPR     = (RCC->CCIPR & ~RCC_CCIPR_USART3SEL) | RCC_CCIPR_USART3SEL_0;   /* SYSCLK */

    GPIOC->MODER  = (GPIOC->MODER & ~((3UL << 8) | (3UL << 10))) | (2UL << 8) | (2UL << 10);
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~((0xFUL << 16) | (0xFUL << 20))) | (7UL << 16) | (7UL << 20);
    GPIOC->OTYPER &= ~((1UL << 4) | (1UL << 5));
    GPIOC->PUPDR  = (GPIOC->PUPDR & ~((3UL << 8) | (3UL << 10))) | (1UL << 10);  /* RX idles high if unplugged */

    USART3->CR1 = 0U;
    USART3->CR2 = 0U;
    USART3->CR3 = 0U;
    USART3->BRR = (CPU_HZ + LINK_BAUD / 2U) / LINK_BAUD;
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    while ((USART3->ISR & USART_ISR_TEACK) == 0U) { }
    while ((USART3->ISR & USART_ISR_REACK) == 0U) { }

    NVIC_SetPriority(USART3_IRQn, PRIO_LINK);
    NVIC_EnableIRQ(USART3_IRQn);
}

uint32_t Link_Requests(void) { return n_req; }
uint32_t Link_Errors(void)   { return n_err; }

static void queue(const char *s, const char *end)
{
    while (s < end) {
        uint32_t next = (tx_head + 1U) % LINK_TX_LEN;
        if (next == tx_tail) return;               /* P2 stopped reading: drop the rest */
        tx[tx_head] = *s++;
        tx_head = next;
    }
    USART3->CR1 |= USART_CR1_TXEIE;
}

static int is_cmd(const char *a, const char *b)
{
    while (*a && *b) {
        char c = *a++;
        if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (c != *b++) return 0;
    }
    return *a == 0 && *b == 0;
}

static void handle_line(void)
{
    char out[48];
    char *p = out;

    if (is_cmd(line, "POS?")) {
        /* snapshot first, so t_us and enc are as close together as possible */
        uint32_t t   = TIM5->CNT;
        int32_t  enc = Encoder_Count();
        state_t  st  = state;

        p = fmt_str(p, "POS,");
        p = fmt_u32(p, t);   *p++ = ',';
        p = fmt_i32(p, enc); *p++ = ',';
        p = fmt_str(p, State_Str(st));
        *p++ = '\n';
        n_req++;
    } else {
        p = fmt_str(p, "ERR 1 unknown command\n");
        n_err++;
    }
    queue(out, p);
}

void USART3_IRQHandler(void)
{
    uint32_t isr = USART3->ISR;

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
        USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;

    if (isr & USART_ISR_RXNE) {
        char c = (char)(USART3->RDR & 0xFFU);
        if (c == '\n' || c == '\r') {
            if (len > 0U) { line[len] = 0; len = 0U; handle_line(); }
        } else if (len < LINK_LINE_LEN - 1U) {
            line[len++] = c;
        } else {
            len = 0U;                               /* overlong garbage: start over */
        }
    }

    if ((USART3->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE)) {
        if (tx_tail != tx_head) {
            USART3->TDR = (uint8_t)tx[tx_tail];
            tx_tail = (tx_tail + 1U) % LINK_TX_LEN;
        } else {
            USART3->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}
