#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "stm32l476xx.h"
#include "SysClock.h"
#include "config.h"
#include "stepper.h"
#include "limits.h"
#include "I2C.h"
#include "ssd1306.h"
#include "UART.h"

#define FAULT_CHECK_PERIOD_US  10000UL  /* Check limits every 10 ms (100 Hz) */
#define FAULT_DEBOUNCE_COUNT   3U       /* Require 3 consecutive trips (30 ms) */
#define BTN_DEBOUNCE_US  250000UL  /* 250 ms software debounce for blue button */

#define LD2_PIN         5U
#define CMD_BUF_LEN     64U
#define OLED_PERIOD_US  200000UL  /* 5 Hz refresh rate per spec */

/* UART RX line buffer (filled by USART2 ISR, consumed by main loop) */
static volatile char    rx_line[CMD_BUF_LEN];
static volatile uint8_t rx_idx   = 0U;
static volatile uint8_t rx_ready = 0U;

/* Runtime settings */
static uint8_t  is_homed        = 1U;
static uint8_t  backoff_pending = 0U;
static uint8_t  is_backing_off  = 0U;
static uint8_t  cur_mstep       = MICROSTEP; /* 16 for 1/16 stepping */
static uint32_t telemetry_hz    = DEFAULT_TELEM_HZ;
static float    steps_per_mm    = (float)(FULL_STEPS_REV * MICROSTEP) / BELT_MM_PER_REV;
static char     fault_msg[20]   = "NONE";
static uint8_t  limit_trip_cnt  = 0U;
static uint8_t  home_trip_cnt   = 0U;

static volatile uint8_t  blue_btn_flag  = 0U;
static volatile uint32_t last_btn_us    = 0U;

static void LD2_Init(void);
static void Blue_Button_Init(void);
static void TIM5_Init(void);
static void Process_Command(char *cmd);
static void Update_OLED(void);
static const char *State_ToStr(state_t s);
static void Periodic_Fault_Check(void);

static void Reset_Fault_And_Set_Home(void)
{
    __disable_irq();

    /* 1. Halt any active step pulses */
    Stepper_StopNow();

    /* 2. Clear pending hardware EXTI flags & software debounce counters for limits */
    EXTI->PR1      = (1UL << HOME_PIN) | (1UL << FAR_PIN);
    limit_trip_cnt = 0U;
    home_trip_cnt  = 0U;

    /* 3. Clear fault state and homing flags */
    backoff_pending = 0U;
    is_backing_off  = 0U;

    /* 4. Zero current position and mark as homed/ready */
    Stepper_SetHomed();   /* sets position = 0 and state = READY */
    is_homed   = 1U;

    /* 5. Turn off fault LED (LD2) */
    GPIOA->BSRR = (1UL << (LD2_PIN + 16U));
	
	  state = READY;

    __enable_irq();

    USART2_WriteString("BLUE BTN: FAULT RESET, LIMITS CLEARED, HOME SET (0.00mm)\r\n");
}

int main(void)
{
	  uint32_t last_fault_us = 0U;
    uint32_t last_oled_us = 0U;
    char cmd_copy[CMD_BUF_LEN];

    System_Clock_Init();

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN |
                    RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;

    LD2_Init();
    //TIM5_Init();
    //I2C_GPIO_init();
    //I2C_Initialization(I2C1); 
    UART2_Init();
    Stepper_Init();
    //Limits_Init();
    Blue_Button_Init();

    //ssd1306_Init();
    //ssd1306_Fill(Black);
    //ssd1306_SetCursor(2, 0);
    //ssd1306_WriteString("P1 Ready", Font_11x18, White);
    //ssd1306_UpdateScreen();

    /* Check NC limit switches at boot 
    if (Limit_HomeTripped() || Limit_FarTripped()) {
        state = FAULT;
        strncpy(fault_msg, "BOOT LIMIT", sizeof(fault_msg) - 1U);
    }*/

    USART2_WriteString("P1 Slider Ready (1/16 NEMA23)\r\n");

while (1) {

	//state = READY;
	
	if (blue_btn_flag) {
    blue_btn_flag = 0U;
    Reset_Fault_And_Set_Home();
	}
        // 1. Periodic debounced fault & limit check (every 10 ms)
        if ((uint32_t)(TIM5->CNT - last_fault_us) >= FAULT_CHECK_PERIOD_US) {
            last_fault_us = TIM5->CNT;
            Periodic_Fault_Check();
        }

        // 2. Handle homing backoff once home switch is confirmed 
        if (backoff_pending && (state == READY) && !Stepper_Busy()) {
            backoff_pending = 0U;
            is_backing_off  = 1U;
            Stepper_MoveSteps(BACKOFF_STEPS, HOMING_RATE_SPS, AWAY_DIR);
            while (Stepper_Busy()) {
                // Still run periodic fault check on far limit during backoff 
                if ((uint32_t)(TIM5->CNT - last_fault_us) >= FAULT_CHECK_PERIOD_US) {
                    last_fault_us = TIM5->CNT;
                    Periodic_Fault_Check();
                }
            }
            is_backing_off = 0U;
            if (state != FAULT) {
                Stepper_SetHomed();
                is_homed = 1U;
            }
        }

        // 3. Fault LED indicator 
        if (state == FAULT) {
            GPIOA->BSRR = (1UL << LD2_PIN);
        } else {
            GPIOA->BSRR = (1UL << (LD2_PIN + 16U));
        }

        // 4. Process incoming Tera Term UART command/
        if (rx_ready) {
            __disable_irq();
            strncpy(cmd_copy, (const char *)rx_line, CMD_BUF_LEN);
            cmd_copy[CMD_BUF_LEN - 1U] = '\0';
            rx_ready = 0U;
            __enable_irq();

            Process_Command(cmd_copy);
        }
         
        if ((uint32_t)(TIM5->CNT - last_oled_us) >= OLED_PERIOD_US) {
            last_oled_us = TIM5->CNT;
            Update_OLED();
        }
        
    }
}

/* ---------------- Periodic Debounced Fault Check ---------------- */

static void Periodic_Fault_Check(void)
{
    uint8_t home_hit = Limit_HomeTripped();
    uint8_t far_hit  = Limit_FarTripped();

    /* During HOMING, a sustained home switch hit finishes homing instead of faulting */
    if (state == HOMING) {
        if (home_hit) {
            if (++home_trip_cnt >= FAULT_DEBOUNCE_COUNT) {
                home_trip_cnt = 0U;
                Stepper_StopNow();
                state = READY; /* Triggers backoff_pending in main loop */
            }
        } else {
            home_trip_cnt = 0U;
        }
    } else {
        home_trip_cnt = 0U;
    }

    /* Fault conditions:
     * - Far limit tripped at any time
     * - Home limit tripped when NOT homing and NOT backing off the switch
     */
    uint8_t fault_active = far_hit || (home_hit && (state != HOMING) && !is_backing_off);

    if (fault_active) {
        if (limit_trip_cnt < FAULT_DEBOUNCE_COUNT) {
            limit_trip_cnt++;
        }
        if (limit_trip_cnt >= FAULT_DEBOUNCE_COUNT && state != FAULT) {
            Stepper_StopNow();
            backoff_pending = 0U;
            is_backing_off  = 0U;
            state = FAULT;
            USART2_WriteString("FAULT LIMIT\r\n");
        }
    } else {
        /* Switch cleared before threshold: ignore brief edge/noise */
        limit_trip_cnt = 0U;
    }
}

/* ---------------- Command Parser ---------------- */

static void Process_Command(char *cmd)
{
    char reply[96];

    /* Strip trailing \r or \n */
    size_t len = strlen(cmd);
    while (len > 0U && (cmd[len - 1U] == '\r' || cmd[len - 1U] == '\n')) {
        cmd[--len] = '\0';
    }
    if (len == 0U) return;

    /* HOME */
    if (strcmp(cmd, "HOME") == 0) {
        if (Stepper_Busy()) {
            USART2_WriteString("ERR 2 BUSY\r\n");
            return;
        }
        if (Limit_FarTripped()) {
            state = FAULT;
            strncpy(fault_msg, "FAR LIMIT", sizeof(fault_msg) - 1U);
            USART2_WriteString("ERR 3 FAR_LIMIT\r\n");
            return;
        }
        // Clear previous fault if limits are clear
        if (state == FAULT && !Limit_HomeTripped()) {
            state = IDLE;
            strncpy(fault_msg, "NONE", sizeof(fault_msg) - 1U);
        }
        is_homed = 0U;
        if (Limit_HomeTripped()) {
            /* Already on home switch: back off directly */
            state = READY;
            backoff_pending = 1U;
        } else {
            backoff_pending = 1U;
            Stepper_Home();
        }
        USART2_WriteString("OK\r\n");
        return;
    }

    /* STOP */
    if (strcmp(cmd, "STOP") == 0) {
        backoff_pending = 0U;
        Stepper_DecelStop();
        USART2_WriteString("OK\r\n");
        return;
    }

    /* STAT? */
    if (strcmp(cmd, "STAT?") == 0) {
        float pos_mm = (float)Stepper_Position() / steps_per_mm;
        snprintf(reply, sizeof(reply),
                 "STAT,%s,%.2f,%u,%u,%u,%lu\r\n",
                 State_ToStr(state),
                 pos_mm,
                 (unsigned)Limit_HomeTripped(),
                 (unsigned)Limit_FarTripped(),
                 (unsigned)cur_mstep,
                 (unsigned long)telemetry_hz);
        USART2_WriteString(reply);
        return;
    }

    /* MSTEP <1|2|4|8|16> */
    if (strncmp(cmd, "MSTEP ", 6U) == 0) {
        if (Stepper_Busy()) {
            USART2_WriteString("ERR 2 MOVING\r\n");
            return;
        }
        int m = atoi(cmd + 6);
        if (m == 1 || m == 2 || m == 4 || m == 8 || m == 16) {
            cur_mstep = (uint8_t)m;
            steps_per_mm = (float)(FULL_STEPS_REV * cur_mstep) / BELT_MM_PER_REV;
            /* If MS1-MS3 pins are wired to GPIOs, update them here */
            USART2_WriteString("OK\r\n");
        } else {
            USART2_WriteString("ERR 4 BAD_MSTEP\r\n");
        }
        return;
    }

    /* RATE <hz> */
    if (strncmp(cmd, "RATE ", 5U) == 0) {
        int r = atoi(cmd + 5);
        if (r >= 1 && r <= 500) {
            telemetry_hz = (uint32_t)r;
            USART2_WriteString("OK\r\n");
        } else {
            USART2_WriteString("ERR 5 BAD_RATE\r\n");
        }
        return;
    }

    /* MOVE <mm> <v_mm_s> <a_mm_s2> */
    if (strncmp(cmd, "MOVE ", 5U) == 0) {
        float target_mm = 0.0f, v_mm_s = 0.0f, a_mm_s2 = 0.0f;

        if (state == FAULT) {
            USART2_WriteString("ERR 6 FAULT\r\n");
            return;
        }
        if (!is_homed) {
            USART2_WriteString("ERR 7 NOT_HOMED\r\n");
            return;
        }
        if (Stepper_Busy()) {
            USART2_WriteString("ERR 2 BUSY\r\n");
            return;
        }
        if (sscanf(cmd + 5, "%f %f %f", &target_mm, &v_mm_s, &a_mm_s2) != 3) {
            USART2_WriteString("ERR 1 BAD_ARGS\r\n");
            return;
        }
        /* Enforce soft limits strictly */
//        if (target_mm < SOFT_LIMIT_MIN_MM || target_mm > SOFT_LIMIT_MAX_MM) {
//            USART2_WriteString("ERR 8 SOFT_LIMIT\r\n");
//            return;
//        }
        if (v_mm_s <= 0.0f || a_mm_s2 <= 0.0f) {
            USART2_WriteString("ERR 9 BAD_PROFILE\r\n");
            return;
        }

        int32_t target_steps = (int32_t)(target_mm * steps_per_mm + 0.5f);
        int32_t delta = target_steps - Stepper_Position();
        if (delta == 0) {
            USART2_WriteString("OK\r\n");
            return;
        }

        uint8_t  dir     = (delta > 0) ? AWAY_DIR : HOME_DIR;
        uint32_t n_steps = (uint32_t)((delta > 0) ? delta : -delta);
        uint32_t v_sps   = (uint32_t)(v_mm_s  * steps_per_mm);
        uint32_t a_sps2  = (uint32_t)(a_mm_s2 * steps_per_mm);

        if (v_sps < MOVE_VSTART_SPS) v_sps = MOVE_VSTART_SPS;
        if (v_sps > MAX_STEP_RATE_SPS) v_sps = MAX_STEP_RATE_SPS;

        Stepper_MoveTrap(n_steps, v_sps, a_sps2, dir);
        USART2_WriteString("OK\r\n");
        return;
    }

    USART2_WriteString("ERR 1 UNKNOWN_CMD\r\n");
}

/* ---------------- OLED Display ---------------- */

static void Update_OLED(void)
{
    char line[24];
    float pos_mm = (float)Stepper_Position() / steps_per_mm;

    ssd1306_Fill(Black);

    snprintf(line, sizeof(line), "ST:%s", State_ToStr(state));
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString(line, Font_11x18, White);

    snprintf(line, sizeof(line), "P:%.1fmm", pos_mm);
    ssd1306_SetCursor(0, 22);
    ssd1306_WriteString(line, Font_11x18, White);

    if (state == FAULT) {
        snprintf(line, sizeof(line), "F:%s", fault_msg);
    } else {
        snprintf(line, sizeof(line), "MS:1/%u", (unsigned)cur_mstep);
    }
    ssd1306_SetCursor(0, 44);
    ssd1306_WriteString(line, Font_11x18, White);

    ssd1306_UpdateScreen();
}

static const char *State_ToStr(state_t s)
{
    switch (s) {
        case IDLE:    return "IDLE";
        case HOMING:  return "HOMING";
        case READY:   return "IDLE";
        case RUNNING: return "CRUISE";
        case ACCEL:   return "ACCEL";
        case CRUISE:  return "CRUISE";
        case DECEL:   return "DECEL";
        case FAULT:   return "FAULT";
        default:      return "IDLE";
    }
}

/* ---------------- Peripherals & ISRs ---------------- */

static void TIM5_Init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM5EN;
    (void)RCC->APB1ENR1;
    TIM5->CR1 = 0U;
    TIM5->PSC = (CPU_HZ / 1000000UL) - 1UL; /* 1 MHz tick */
    TIM5->ARR = 0xFFFFFFFFUL;
    TIM5->CNT = 0U;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 = TIM_CR1_CEN;
}

static void LD2_Init(void)
{
    GPIOA->MODER &= ~(3UL << (2U * LD2_PIN));
    GPIOA->MODER |=  (1UL << (2U * LD2_PIN));
    GPIOA->BSRR   =  (1UL << (LD2_PIN + 16U));
}

static void Blue_Button_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    GPIOC->MODER &= ~(3UL << (2U * 13U));
    SYSCFG->EXTICR[3] &= ~SYSCFG_EXTICR4_EXTI13;
    SYSCFG->EXTICR[3] |=  SYSCFG_EXTICR4_EXTI13_PC;

    EXTI->IMR1  |=  EXTI_IMR1_IM13;
    EXTI->RTSR1 &= ~EXTI_RTSR1_RT13;
    EXTI->FTSR1 |=  EXTI_FTSR1_FT13;
    EXTI->PR1    =  EXTI_PR1_PIF13;

    NVIC_SetPriority(EXTI15_10_IRQn, 0U);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR1 & EXTI_PR1_PIF13) != 0U) {
        EXTI->PR1 = EXTI_PR1_PIF13;

        uint32_t now = TIM5->CNT;
        if ((uint32_t)(now - last_btn_us) >= BTN_DEBOUNCE_US) {
            last_btn_us   = now;
            blue_btn_flag = 1U;
        }
    }
}

void USART2_IRQHandler(void)
{
    if (USART2->ISR & USART_ISR_ORE) {
        USART2->ICR = USART_ICR_ORECF;
    }
    if (USART2->ISR & USART_ISR_RXNE) {
        char c = (char)(USART2->RDR & 0xFFU);

        /* Ignore new bytes while previous line is still being parsed */
        if (rx_ready) return;

        if (c == '\r' || c == '\n') {
            if (rx_idx > 0U) {
                rx_line[rx_idx] = '\0';
                rx_idx = 0U;
                rx_ready = 1U;
            }
        } else if ((c == '\b' || c == 0x7F) && rx_idx > 0U) {
            rx_idx--;
        } else if (rx_idx < (CMD_BUF_LEN - 1U)) {
            rx_line[rx_idx++] = c;
        }
    }
}