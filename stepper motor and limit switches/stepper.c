#include "stm32l476xx.h"
#include "config.h"
#include "stepper.h"

#define SIG_ON(p)   (GPIOB->BSRR = (1UL << ((p) + 16U)))
#define SIG_OFF(p)  (GPIOB->BSRR = (1UL << (p)))

volatile state_t state = IDLE;
static volatile uint32_t steps_target = 0U;
static volatile uint32_t steps_done   = 0U;
static volatile int32_t  position     = 0;
static volatile uint8_t  cur_dir      = 0U;
static volatile uint8_t  trap_mode    = 0U;
static volatile float    cur_v        = 0.0f;
static float             v_max        = 0.0f;
static float             accel        = 1.0f;

static void pin_init(uint32_t n)
{
    GPIOB->MODER  &= ~(3UL << (2U * n));
    GPIOB->MODER  |=  (1UL << (2U * n));
    GPIOB->OTYPER |=  (1UL << n);
    GPIOB->PUPDR  &= ~(3UL << (2U * n));
    SIG_OFF(n);
}

static void halt(void)
{
    TIM3->CR1 &= ~TIM_CR1_CEN;
    SIG_OFF(STEP_PIN);
}

static void start(uint32_t rate_sps, uint8_t dir)
{
    if (dir) SIG_ON(DIR_PIN); else SIG_OFF(DIR_PIN);
    cur_dir = dir;
    steps_done = 0U;

    TIM3->CR1 &= ~TIM_CR1_CEN;
    TIM3->ARR  = (1000000UL / (2UL * rate_sps)) - 1UL;
    TIM3->CNT  = 0U;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->SR   = 0U;
    TIM3->CR1 |= TIM_CR1_CEN;
}

static void profile_update(void)
{
    float remaining = (float)(steps_target - steps_done);
    float decel_dist = (cur_v * cur_v) / (2.0f * accel);
    state_t next;

    if (remaining <= decel_dist) {
        cur_v -= accel / cur_v;
        if (cur_v < (float)MOVE_VSTART_SPS) cur_v = (float)MOVE_VSTART_SPS;
        next = DECEL;
    } else if (cur_v < v_max) {
        cur_v += accel / cur_v;
        if (cur_v > v_max) cur_v = v_max;
        next = (cur_v >= v_max) ? CRUISE : ACCEL;
    } else {
        next = CRUISE;
    }

    TIM3->ARR = (uint32_t)(500000.0f / cur_v) - 1UL;
    if (state != FAULT) state = next;
}

void Stepper_Init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;
    (void)RCC->APB1ENR1;

    pin_init(STEP_PIN);
    pin_init(DIR_PIN);

    TIM3->CR1  = 0U;
    TIM3->PSC  = (CPU_HZ / 1000000UL) - 1UL;
    TIM3->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM3_IRQn, 1U);
    NVIC_EnableIRQ(TIM3_IRQn);
    state = IDLE;
}

void Stepper_RunConstant(uint32_t rate_sps, uint8_t dir)
{
    if (state == FAULT || rate_sps == 0U) return;
    trap_mode = 0U;
    steps_target = 0U;
    state = RUNNING;
    start(rate_sps, dir);
}

void Stepper_MoveSteps(uint32_t n, uint32_t rate_sps, uint8_t dir)
{
    if (state == FAULT || n == 0U || rate_sps == 0U) return;
    trap_mode = 0U;
    steps_target = n;
    state = RUNNING;
    start(rate_sps, dir);
}

void Stepper_MoveTrap(uint32_t n, uint32_t vmax_sps, uint32_t accel_sps2, uint8_t dir)
{
    if (state == FAULT || n == 0U || vmax_sps == 0U || accel_sps2 == 0U) return;
    trap_mode = 1U;
    steps_target = n;
    v_max = (float)vmax_sps;
    accel = (float)accel_sps2;
    cur_v = (float)MOVE_VSTART_SPS;
    state = ACCEL;
    start(MOVE_VSTART_SPS, dir);
}

void Stepper_Home(void)
{
    if (state == FAULT) return;
    trap_mode = 0U;
    steps_target = 0U;
    state = HOMING;
    start(HOMING_RATE_SPS, HOME_DIR);
}

void Stepper_SetHomed(void)
{
    position = 0;
    state = READY;
}

void Stepper_StopNow(void)
{
    halt();
}

uint8_t Stepper_Busy(void)
{
    return (uint8_t)((state == HOMING) || (state == RUNNING) ||
                     (state == ACCEL) || (state == CRUISE) || (state == DECEL));
}

int32_t Stepper_Position(void)
{
    return position;
}

void TIM3_IRQHandler(void)
{
    if (TIM3->SR & TIM_SR_UIF) {
        TIM3->SR = ~TIM_SR_UIF;

        if ((TIM3->CR1 & TIM_CR1_CEN) == 0U) return;

        GPIOB->ODR ^= (1UL << STEP_PIN);

        if (GPIOB->ODR & (1UL << STEP_PIN)) {
            steps_done++;
            position += (cur_dir == AWAY_DIR) ? 1 : -1;

            if ((steps_target != 0U) && (steps_done >= steps_target)) {
                halt();
                steps_target = 0U;
                if (state != FAULT) state = READY;
                return;
            }

            if (trap_mode) profile_update();
        }
    }
}