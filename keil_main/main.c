#include "stm32l476xx.h"
#include "SysClock.h"
#include "config.h"
#include "stepper.h"
#include "limits.h"
#include "encoder.h"
#include "telemetry.h"
#include "UART.h"
#include "link.h"
#include "OLED.h"
#include "cmd.h"
#include "fmt.h"

/*
 * P1 slider controller, Team 1.
 * Main loop: command parser, telemetry formatter, OLED refresh. Everything
 * time-critical runs in hardware or interrupts:
 *   EXTI0/1 limits (prio 0) > TIM3 step (1) > TIM6 sample (2) > USART3 POS? (3) > USART2 (4)
 */

/* no semihosting: the board must boot without a debugger attached */
__asm(".global __use_no_semihosting");
void _sys_exit(int rc)                   { (void)rc; while (1) { } }
void _ttywrch(int ch)                    { (void)ch; }
char *_sys_command_string(char *cmd, int len) { (void)len; cmd[0] = 0; return cmd; }

static volatile uint8_t  btn_flag = 0U;
static volatile uint32_t btn_last = 0U;

static void LD2_Init(void)
{
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << (2U * LD2_PIN))) | (1UL << (2U * LD2_PIN));
    GPIOA->BSRR  = (1UL << (LD2_PIN + 16U));
}

static void Button_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    GPIOC->MODER &= ~(3UL << (2U * BTN_PIN));
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~SYSCFG_EXTICR4_EXTI13) | SYSCFG_EXTICR4_EXTI13_PC;
    EXTI->FTSR1 |= EXTI_FTSR1_FT13;
    EXTI->RTSR1 &= ~EXTI_RTSR1_RT13;
    EXTI->PR1    = EXTI_PR1_PIF13;
    EXTI->IMR1  |= EXTI_IMR1_IM13;
    NVIC_SetPriority(EXTI15_10_IRQn, PRIO_BUTTON);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void EXTI15_10_IRQHandler(void)
{
    if (EXTI->PR1 & EXTI_PR1_PIF13) {
        uint32_t now = TIM5->CNT;
        EXTI->PR1 = EXTI_PR1_PIF13;
        if ((uint32_t)(now - btn_last) >= BTN_DEBOUNCE_US) { btn_last = now; btn_flag = 1U; }
    }
}

/* ---------------- OLED status screen ---------------- */

static float oled_vel = 0.0f;   /* mm/s, encoder count difference over 100 ms */

static void OLED_Frame(void)
{
    char b[24];
    char *p;
    state_t st = state;
    float enc_mm = (float)Encoder_Count() / ENC_COUNTS_PER_MM;

    p = fmt_str(b, "P1 SLIDER  ");
    p = fmt_str(p, State_Str(st));
    *p = 0;
    OLED_Print(0, b, 1U);                                   /* inverted header: state */

    p = fmt_str(b, "POS ");  p = fmt_fix(p, enc_mm, 2);  p = fmt_str(p, " MM");  *p = 0;
    OLED_Print(1, b, 0U);

    p = fmt_str(b, "VEL ");  p = fmt_fix(p, oled_vel, 1); p = fmt_str(p, " MM/S"); *p = 0;
    OLED_Print(2, b, 0U);

    p = fmt_str(b, "MSTEP 1/"); p = fmt_u32(p, Stepper_Microstep()); *p = 0;
    OLED_Print(3, b, 0U);

    p = fmt_str(b, "ENC ");  p = fmt_i32(p, Encoder_Count()); *p = 0;
    OLED_Print(4, b, 0U);

    p = fmt_str(b, "CMD ");  p = fmt_i32(p, Stepper_CmdSteps()); *p = 0;
    OLED_Print(5, b, 0U);

    p = fmt_str(b, "TEL ");  p = fmt_u32(p, Telemetry_Rate());
    p = fmt_str(p, Stepper_Homed() ? "HZ  HOMED" : "HZ  NOT HOMED"); *p = 0;
    OLED_Print(6, b, 0U);

    if (st == ST_FAULT) {
        p = fmt_str(b, "F: "); p = fmt_str(p, Stepper_FaultReason()); *p = 0;
        OLED_Print(7, b, 1U);
    } else {
        p = fmt_str(b, "LIM H");  p = fmt_u32(p, Limit_HomeTripped());
        p = fmt_str(p, " F");     p = fmt_u32(p, Limit_FarTripped());
        p = fmt_str(p, " POS? "); p = fmt_u32(p, Link_Requests() % 100000U); *p = 0;
        OLED_Print(7, b, 0U);
    }
    OLED_Show();
}

/* ---------------- main ---------------- */

int main(void)
{
    char line[CMD_BUF_LEN];
    uint32_t t_oled, t_vel;
    int32_t  enc_prev;

    System_Clock_Init();
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;

    Timebase_Init();                 /* TIM5 first: everything else timestamps with it */
    LD2_Init();
    Stepper_Init();                  /* STEP idle, driver disabled */
    Encoder_Init();
    Limits_Init();
    UART2_Init();
    Link_Init();
    Button_Init();
    OLED_Init();
    Telemetry_Init(TELEM_DEFAULT_HZ);

    if (Limit_FarTripped()) Stepper_Fault("FAR AT BOOT");

    UART_Write("# P1 slider ready. NEMA23 DIV268N FPB45, MSTEP 1/16. Send HOME first.\r\n");
    if (!OLED_Ok()) UART_Write("# OLED did not ACK at OLED_ADDR\r\n");

    t_oled = t_vel = Time_Us();
    enc_prev = Encoder_Count();

    while (1) {
        Stepper_Task();

        if (UART_GetLine(line, sizeof(line))) Cmd_Process(line);

        //Telemetry_Task();

        if (btn_flag) {
            btn_flag = 0U;
            switch (Stepper_SetHomeHere()) {
                case 0:  UART_Write("# BUTTON: home set here, position and encoder zeroed\r\n"); break;
                case -1: UART_Write("# BUTTON: ignored while moving, send STOP first\r\n");     break;
                default: UART_Write("# BUTTON: refused, far limit switch is open\r\n");          break;
            }
        }

        if ((uint32_t)(Time_Us() - t_vel) >= OLED_VEL_WINDOW_US) {
            int32_t e = Encoder_Count();
            uint32_t now = Time_Us();
            oled_vel = (float)(e - enc_prev) / ENC_COUNTS_PER_MM * 1.0e6f / (float)(now - t_vel);
            enc_prev = e;
            t_vel = now;
        }

        if ((uint32_t)(Time_Us() - t_oled) >= OLED_PERIOD_US) {
            t_oled += OLED_PERIOD_US;
            OLED_Frame();
        }
        OLED_Task();

        GPIOA->BSRR = (state == ST_FAULT) ? (1UL << LD2_PIN) : (1UL << (LD2_PIN + 16U));
    }
}
