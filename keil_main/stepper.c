#include "stm32l476xx.h"
#include "config.h"
#include "stepper.h"
#include "encoder.h"
#include "limits.h"
#include "telemetry.h"

/*
 * STEP = GPIO on STEP_PIN (PB3 / D3, the original wiring), open-drain into PUL-,
 * timed by TIM3: the update interrupt pulls STEP low (one step), the CC1
 * interrupt at CCR1 = STEP_PULSE_US releases it. Every update event is one
 * step. The update ISR counts it and writes the next period to the ARR
 * preload (trapezoid). A move ends by stopping the counter at the update
 * after the last step, without starting another pulse.
 *
 * Position is kept in 1/16-step units (pos16) so MSTEP can change without
 * losing it; cmd_steps is pos16 in the current microstep setting.
 */

#define PIN_LOW(port, p)   ((port)->BSRR = (1UL << ((p) + 16U)))
#define PIN_HIGH(port, p)  ((port)->BSRR = (1UL << (p)))

#define MIN_SPS  ((float)STEP_TIMER_HZ / 65000.0f)

typedef enum { PH_NONE, PH_SEEK, PH_BACKOFF_PENDING, PH_BACKOFF, PH_BACKOFF_DONE } phase_t;

volatile state_t state = ST_IDLE;

static volatile phase_t  phase       = PH_NONE;
static volatile int32_t  pos16       = 0;
static volatile int32_t  inc16       = 1;      /* +-(16/mstep) per step */
static volatile uint32_t n_target    = 0;
static volatile uint32_t n_done      = 0;
static volatile uint8_t  finishing   = 0;
static volatile uint8_t  running     = 0;
static volatile uint8_t  stop_req    = 0;
static volatile uint8_t  homed       = 0;
static volatile const char *fault_reason = "NONE";

static uint32_t mstep    = MICROSTEP_DEFAULT;
static float    v_cur, v_max, v_start, accel;
static int32_t  lim_lo16, lim_hi16;           /* soft limits plus guard, 1/16 steps */

/* ---------------- helpers ---------------- */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static uint32_t period_ticks(float v)
{
    uint32_t t = (uint32_t)((float)STEP_TIMER_HZ / v);
    if (t < 2U * STEP_PULSE_US) t = 2U * STEP_PULSE_US;
    if (t > 65536U) t = 65536U;
    return t - 1U;
}

static void driver_enable(uint8_t on)
{
#if DRV_EN_USED
    if (on) PIN_HIGH(EN_PORT, EN_PIN);   /* released: EN opto off, outputs on */
    else    PIN_LOW(EN_PORT, EN_PIN);    /* EN opto on, driver outputs off */
#else
    (void)on;
#endif
}

static void set_dir(uint8_t away)
{
    uint8_t active = (uint8_t)(away ? DIR_AWAY_ACTIVE : !DIR_AWAY_ACTIVE);
    if (active) PIN_LOW(DIR_PORT, DIR_PIN); else PIN_HIGH(DIR_PORT, DIR_PIN);
}

static void halt(void)
{
    TIM3->CR1 &= ~TIM_CR1_CEN;
    PIN_HIGH(STEP_PORT, STEP_PIN);     /* PUL- released */
    finishing = 0U;
    running   = 0U;
    stop_req  = 0U;
}

static void recalc_limits(void)
{
    float spm16 = (float)(FULL_STEPS_REV * MICROSTEP_MAX) / RAIL_MM_PER_REV;
    lim_lo16 = (int32_t)((SOFT_LIMIT_MIN_MM - SOFT_LIMIT_GUARD_MM) * spm16);
    lim_hi16 = (int32_t)((SOFT_LIMIT_MAX_MM + SOFT_LIMIT_GUARD_MM) * spm16);
}

/* called once per emitted step, from start() or the ISR */
static void after_step(void)
{
    float remaining, decel_steps;
    state_t next;

    if (phase == PH_NONE && homed && (pos16 < lim_lo16 || pos16 > lim_hi16)) {
        Stepper_Fault("SOFT LIMIT");
        return;
    }

    if (stop_req) {
        /* shorten the move to what it takes to slow down from here */
        uint32_t need = (uint32_t)((v_cur * v_cur - v_start * v_start) / (2.0f * accel)) + 1U;
        if (n_done + need < n_target) n_target = n_done + need;
        stop_req = 0U;
    }

    if (n_done >= n_target) {
        TIM3->CCR1 = 0U;           /* next period: no pulse */
        finishing  = 1U;
        return;
    }

    remaining   = (float)(n_target - n_done);
    decel_steps = (v_cur * v_cur - v_start * v_start) / (2.0f * accel);

    if (remaining <= decel_steps) {
        v_cur -= accel / v_cur;
        if (v_cur < v_start) v_cur = v_start;
        next = ST_DECEL;
    } else if (v_cur < v_max) {
        v_cur += accel / v_cur;
        if (v_cur >= v_max) { v_cur = v_max; next = ST_CRUISE; }
        else next = ST_ACCEL;
    } else {
        next = ST_CRUISE;
    }

    TIM3->ARR = period_ticks(v_cur);
    if (phase == PH_NONE && state != ST_FAULT) state = next;
}

static void move_done(void)
{
    if (state == ST_FAULT) return;
    switch (phase) {
        case PH_SEEK:    Stepper_Fault("HOME NOT FOUND"); break;
        case PH_BACKOFF: phase = PH_BACKOFF_DONE;          break;
        default:         phase = PH_NONE; state = ST_IDLE; break;
    }
}

/* main-loop context only, timer stopped */
static void start(uint32_t n, uint8_t away, float vmax_sps, float a_sps2)
{
    uint32_t t0;

    float vmax_lim = (float)MAX_STEP_RATE_SPS;
    v_max   = clampf(vmax_sps, MIN_SPS, vmax_lim);
    v_start = clampf(V_START_MM_S * Stepper_StepsPerMm(), MIN_SPS, v_max);
    accel   = (a_sps2 > 1.0f) ? a_sps2 : 1.0f;
    v_cur   = v_start;

    inc16     = (int32_t)(MICROSTEP_MAX / mstep) * (away ? 1 : -1);
    n_target  = n;
    n_done    = 0U;
    finishing = 0U;
    stop_req  = 0U;

    driver_enable(1U);
    set_dir(away);
    t0 = TIM5->CNT;
    while ((uint32_t)(TIM5->CNT - t0) < DIR_SETUP_US) { }

    TIM3->CR1  &= ~TIM_CR1_CEN;
    TIM3->CCR1  = STEP_PULSE_US;
    TIM3->ARR   = period_ticks(v_cur);
    TIM3->EGR   = TIM_EGR_UG;          /* load preloads, URS=1 so no interrupt */
    TIM3->CNT   = 0U;
    TIM3->SR    = 0U;

    __disable_irq();
    running = 1U;
    n_done  = 1U;                      /* the pulse that starts right now */
    pos16  += inc16;
    after_step();                      /* preloads the second period */
    if (state != ST_FAULT) {
        PIN_LOW(STEP_PORT, STEP_PIN);  /* first pulse; CC1 releases it */
        TIM3->CR1 |= TIM_CR1_CEN;
    }
    __enable_irq();
}

/* ---------------- public ---------------- */

void Stepper_Init(void)
{
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;
    (void)RCC->APB1ENR1;

    /* released (high) before switching to output: no glitch on PUL-/DIR-/EN- */
    PIN_HIGH(STEP_PORT, STEP_PIN);
    PIN_HIGH(DIR_PORT, DIR_PIN);
#if DRV_EN_USED
    PIN_HIGH(EN_PORT, EN_PIN);
#endif

    /* STEP: GPIO output, driven from the TIM3 interrupts */
    STEP_PORT->MODER   = (STEP_PORT->MODER & ~(3UL << (2U * STEP_PIN))) | (1UL << (2U * STEP_PIN));
    STEP_PORT->OSPEEDR |= (2UL << (2U * STEP_PIN));
    STEP_PORT->PUPDR   &= ~(3UL << (2U * STEP_PIN));

    /* DIR and EN: GPIO outputs */
    DIR_PORT->MODER = (DIR_PORT->MODER & ~(3UL << (2U * DIR_PIN))) | (1UL << (2U * DIR_PIN));
    DIR_PORT->PUPDR &= ~(3UL << (2U * DIR_PIN));
#if DRV_EN_USED
    EN_PORT->MODER = (EN_PORT->MODER & ~(3UL << (2U * EN_PIN))) | (1UL << (2U * EN_PIN));
    EN_PORT->PUPDR &= ~(3UL << (2U * EN_PIN));
#endif

#if DRV_OPEN_DRAIN
    STEP_PORT->OTYPER |= (1UL << STEP_PIN);
    DIR_PORT->OTYPER  |= (1UL << DIR_PIN);
#else
    STEP_PORT->OTYPER &= ~(1UL << STEP_PIN);
    DIR_PORT->OTYPER  &= ~(1UL << DIR_PIN);
#endif
#if DRV_EN_USED
#if DRV_OPEN_DRAIN
    EN_PORT->OTYPER   |= (1UL << EN_PIN);
#else
    EN_PORT->OTYPER   &= ~(1UL << EN_PIN);
#endif
    driver_enable(0U);                 /* motor off until the first move */
#endif

    TIM3->CR1   = TIM_CR1_ARPE | TIM_CR1_URS;
    TIM3->PSC   = (TIMER_CLK_HZ / STEP_TIMER_HZ) - 1UL;
    TIM3->CCMR1 = TIM_CCMR1_OC1PE;     /* CC1 compare only, no pin output */
    TIM3->CCER  = 0U;
    TIM3->CCR1  = STEP_PULSE_US;
    TIM3->ARR   = 0xFFFFU;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->SR    = 0U;
    TIM3->DIER  = TIM_DIER_UIE | TIM_DIER_CC1IE;

    recalc_limits();

    NVIC_SetPriority(TIM3_IRQn, PRIO_STEP);
    NVIC_EnableIRQ(TIM3_IRQn);
    state = ST_IDLE;
}

void TIM3_IRQHandler(void)
{
    uint32_t sr = TIM3->SR;

    if (sr & TIM_SR_CC1IF) {
        TIM3->SR = ~TIM_SR_CC1IF;
        PIN_HIGH(STEP_PORT, STEP_PIN);   /* end of the step pulse */
    }
    if ((sr & TIM_SR_UIF) == 0U) return;
    TIM3->SR = ~TIM_SR_UIF;
    if (!running) return;

    if (finishing) {
        halt();
        move_done();
        return;
    }
    PIN_LOW(STEP_PORT, STEP_PIN);        /* start of this step's pulse */
    n_done++;
    pos16 += inc16;
    after_step();
}

void Stepper_Task(void)
{
    if (phase == PH_BACKOFF_PENDING && !running && state == ST_HOMING) {
        phase = PH_BACKOFF;
        start((uint32_t)(BACKOFF_MM * Stepper_StepsPerMm()) + 1U, 1U,
              BACKOFF_MM_S * Stepper_StepsPerMm(), HOMING_A_MM_S2 * Stepper_StepsPerMm());
    }
    if (phase == PH_BACKOFF_DONE) {
        if (Limit_HomeTripped()) {
            Stepper_Fault("HOME STUCK");
            return;
        }
        __disable_irq();
        pos16 = 0;
        Encoder_Zero();
        homed = 1U;
        phase = PH_NONE;
        state = ST_IDLE;
        __enable_irq();
    }
}

int Stepper_Home(void)
{
    if (Stepper_Busy()) return -1;
    if (Limit_FarTripped()) return -2;
#if !LIMITS_INSTALLED
    return Stepper_SetHomeHere();      /* nothing to seek: zero where it stands */
#endif

    Stepper_ClearFault();
    homed = 0U;
    state = ST_HOMING;
    driver_enable(1U);

    if (Limit_HomeTripped()) {
        phase = PH_BACKOFF_PENDING;    /* already on the switch */
    } else {
        phase = PH_SEEK;
        start((uint32_t)(HOME_MAX_TRAVEL_MM * Stepper_StepsPerMm()), 0U,
              HOMING_MM_S * Stepper_StepsPerMm(), HOMING_A_MM_S2 * Stepper_StepsPerMm());
    }
    return 0;
}

int Stepper_MoveTo(int32_t target_steps, float v_sps, float a_sps2)
{
    int32_t step16 = (int32_t)(MICROSTEP_MAX / mstep);
    int32_t delta16, n;

    if (state == ST_FAULT || !homed || Stepper_Busy()) return -1;

    delta16 = target_steps * step16 - pos16;
    n = (delta16 >= 0 ? delta16 + step16 / 2 : -delta16 + step16 / 2) / step16;
    if (n == 0) return 0;

    phase = PH_NONE;
    state = ST_ACCEL;
    start((uint32_t)n, (uint8_t)(delta16 > 0), v_sps, a_sps2);
    return 0;
}

void Stepper_Stop(void)
{
    if (running) {
        if (phase == PH_SEEK || phase == PH_BACKOFF) {
            /* abandon homing: not homed, decelerate and go idle */
            __disable_irq();
            phase = PH_NONE;
            homed = 0U;
            __enable_irq();
        }
        stop_req = 1U;
    } else if (phase == PH_BACKOFF_PENDING) {
        phase = PH_NONE;
        state = ST_IDLE;
    }
}

void Stepper_Fault(const char *reason)
{
    halt();
    phase = PH_NONE;
    homed = 0U;
    fault_reason = reason;
    state = ST_FAULT;
#if DRV_DISABLE_IN_FAULT
    driver_enable(0U);
#endif
}

void Stepper_ClearFault(void)
{
    if (state != ST_FAULT) return;
    fault_reason = "NONE";
    state = ST_IDLE;
}

/* Take the carriage's current spot as home: clear a FAULT, zero the step count
 * and the encoder, mark homed. Refused while moving (-1) or with the far switch open (-2). */
int Stepper_SetHomeHere(void)
{
    if (Stepper_Busy()) return -1;
    if (Limit_FarTripped()) return -2;

    __disable_irq();
    halt();
    phase        = PH_NONE;
    pos16        = 0;
    Encoder_Zero();
    homed        = 1U;
    fault_reason = "NONE";
    state        = ST_IDLE;
    __enable_irq();

    EXTI->PR1 = (1UL << HOME_PIN) | (1UL << FAR_PIN);   /* drop stale limit edges */
    driver_enable(1U);                                  /* hold position */
    return 0;
}

void Stepper_LimitHit(uint32_t pin)
{
    if (pin == HOME_PIN) {
        if (phase == PH_SEEK) {
            halt();
            phase = PH_BACKOFF_PENDING;
            return;
        }
        if (phase == PH_BACKOFF_PENDING || phase == PH_BACKOFF) return;  /* bounce while leaving */
        Stepper_Fault("HOME LIMIT");
    } else {
        Stepper_Fault("FAR LIMIT");
    }
}

int Stepper_SetMicrostep(uint32_t m)
{
    if (Stepper_Busy()) return -1;
    if (m != 1U && m != 2U && m != 4U && m != 8U && m != 16U) return -2;
    mstep = m;
    return 0;
}

uint32_t    Stepper_Microstep(void)   { return mstep; }
float       Stepper_StepsPerMm(void)  { return (float)(FULL_STEPS_REV * mstep) / RAIL_MM_PER_REV; }
int32_t     Stepper_CmdSteps(void)    { return pos16 / (int32_t)(MICROSTEP_MAX / mstep); }
uint8_t     Stepper_Homed(void)       { return homed; }
const char *Stepper_FaultReason(void) { return (const char *)fault_reason; }

uint8_t Stepper_Busy(void)
{
    state_t s = state;
    return (uint8_t)(running || s == ST_HOMING || s == ST_ACCEL || s == ST_CRUISE || s == ST_DECEL);
}

const char *State_Str(state_t s)
{
    switch (s) {
        case ST_IDLE:   return "IDLE";
        case ST_HOMING: return "HOMING";
        case ST_ACCEL:  return "ACCEL";
        case ST_CRUISE: return "CRUISE";
        case ST_DECEL:  return "DECEL";
        case ST_FAULT:  return "FAULT";
        default:        return "IDLE";
    }
}
