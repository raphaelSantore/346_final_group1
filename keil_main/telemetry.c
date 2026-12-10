#include "stm32l476xx.h"
#include "config.h"
#include "telemetry.h"
#include "encoder.h"
#include "stepper.h"
#include "UART.h"
#include "fmt.h"

/* TIM6 ISR copies TIM5, TIM2 CNT, cmd_steps and state into a ring every 1/RATE s.
 * The main loop drains the ring into T,<t_us>,<enc>,<cmd_steps>,<state> lines. */

typedef struct { uint32_t t; int32_t enc; int32_t cmd; uint8_t st; } sample_t;

static sample_t          ring[TELEM_BUF_LEN];
static volatile uint32_t head = 0, tail = 0;
static volatile uint32_t dropped = 0;
static uint32_t          rate_hz = 0;

void Timebase_Init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM5EN;
    (void)RCC->APB1ENR1;
    TIM5->CR1 = 0U;
    TIM5->PSC = (TIMER_CLK_HZ / TIMESTAMP_HZ) - 1UL;
    TIM5->ARR = 0xFFFFFFFFUL;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CNT = 0U;
    TIM5->CR1 = TIM_CR1_CEN;
}

void Telemetry_Init(uint32_t hz)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM6EN;
    (void)RCC->APB1ENR1;
    TIM6->CR1  = TIM_CR1_URS;
    TIM6->PSC  = (TIMER_CLK_HZ / TELEM_TICK_HZ) - 1UL;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, PRIO_SAMPLE);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    (void)Telemetry_SetRate(hz);
}

int Telemetry_SetRate(uint32_t hz)
{
    if (hz > TELEM_MAX_HZ) return -1;
    TIM6->CR1 &= ~TIM_CR1_CEN;
    rate_hz = hz;
    if (hz == 0U) return 0;
    TIM6->ARR = (TELEM_TICK_HZ / hz) - 1UL;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->CNT = 0U;
    TIM6->SR  = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;
    return 0;
}

uint32_t Telemetry_Rate(void)    { return rate_hz; }
uint32_t Telemetry_Dropped(void) { return dropped; }

void TIM6_DAC_IRQHandler(void)
{
    uint32_t next;
    sample_t *s;

    if ((TIM6->SR & TIM_SR_UIF) == 0U) return;
    TIM6->SR = ~TIM_SR_UIF;

    next = (head + 1U) % TELEM_BUF_LEN;
    if (next == tail) { dropped++; return; }
    s = &ring[head];
    s->t   = TIM5->CNT;
    s->enc = Encoder_Count();
    s->cmd = Stepper_CmdSteps();
    s->st  = (uint8_t)state;
    head = next;
}

void Telemetry_Task(void)
{
    char line[64];
    char *p;
    sample_t s;

    while (tail != head) {
        if (UART_TxFree() < sizeof(line)) return;    /* let the TX ring drain, keep the sample */
        s = ring[tail];
        tail = (tail + 1U) % TELEM_BUF_LEN;

        p = line;
        *p++ = 'T'; *p++ = ',';
        p = fmt_u32(p, s.t);   *p++ = ',';
        p = fmt_i32(p, s.enc); *p++ = ',';
        p = fmt_i32(p, s.cmd); *p++ = ',';
        p = fmt_str(p, State_Str((state_t)s.st));
        *p++ = '\r'; *p++ = '\n'; *p = 0;
        UART_Write(line);
    }
}
