#ifndef CONFIG_H
#define CONFIG_H

/*
 * P1 slider controller, Team 1. Every tunable constant lives here, so another
 * bench only changes this file. Pin map and wiring: PINOUT.md.
 *
 * Rig: NEMA 23 bipolar stepper, HY-DIV268N-5A driver (TB6600 class, opto-isolated
 * PUL/DIR/EN, microstep and current on DIP switches), FUYU FPB45 belt actuator,
 * AMT103 encoder on a GT2 20-tooth idler (project description), NC limit switches.
 */

/* ---------------- Clocks ---------------- */
#define CPU_HZ              80000000UL  /* SYSCLK = HCLK = PCLK1 = PCLK2 */
#define TIMER_CLK_HZ        80000000UL  /* APB prescalers are 1, so timers run at 80 MHz */
#define TIMESTAMP_HZ        1000000UL   /* TIM5, 1 us per tick, wraps after 71.6 min */

/* ---------------- Mechanics ---------------- */
#define FULL_STEPS_REV      200U        /* 1.8 deg NEMA 23 */
#define MICROSTEP_DEFAULT   16U         /* must match driver DIP SW1-SW3 (1/16 = ON OFF OFF) */
#define MICROSTEP_MAX       16U         /* driver tops out at 1/16 */
#define RAIL_MM_PER_REV     69.55f      /* measured carriage travel per motor rev (Test 1) */
/* steps/mm at 1/16 = 200*16/69.55 = 46.0, i.e. 21.7 um per microstep */

/* Encoder counts per mm of carriage travel, x4 decoding, measured (Test 1):
 * counts/mm = ENC count after the move / distance actually moved.
 * MOVE 50 read 58 mm with the 100 counts/mm nominal (1000 PPR on a 40 mm idler),
 * so the rig gives about 58 * 100 / 50 = 116. Refine with the exact STAT? count. */
#define ENC_COUNTS_PER_MM   116.0f
#define ENC_INVERT          0U          /* 1 if counts fall while moving away from home */
#define ENC_FILTER          3U          /* TIM2 ICxF, 0011 = 8 samples at 80 MHz (100 ns) */

/* ---------------- Travel and soft limits (mm from home, after backoff) ---------------- */
#define SOFT_LIMIT_MIN_MM   0.0f
#define SOFT_LIMIT_MAX_MM   450.0f      /* Test 1 moves to 300 mm. Keep below the far switch */
#define SOFT_LIMIT_GUARD_MM 2.0f        /* step ISR faults if commanded position passes a limit by this much */

/* ---------------- Motion limits ---------------- */
#define V_MAX_MM_S          500.0f      /* MOVE refuses faster cruise */
#define A_MAX_MM_S2         5000.0f     /* MOVE refuses higher acceleration */
#define V_START_MM_S        2.0f        /* profile starts and ends here (below the pull-in rate) */
#define MAX_STEP_RATE_SPS   20000UL     /* DIV268N opto input limit, keep <= 20 kHz */
#define STEP_TIMER_HZ       1000000UL   /* TIM3 tick: 1 us resolution, 16-bit ARR -> >= 16 steps/s */
#define STEP_PULSE_US       5U          /* low time on PUL- (driver needs >= 2.5 us) */
#define DIR_SETUP_US        10U         /* DIR settles this long before the first STEP */

/* ---------------- Homing ---------------- */
#define HOMING_MM_S         20.0f       /* seek speed toward the home switch */
#define HOMING_A_MM_S2      200.0f      /* used to stop a homing seek */
#define BACKOFF_MM          5.0f       /* move off the switch, then zero there */
#define BACKOFF_MM_S        5.0f
#define HOME_MAX_TRAVEL_MM  450.0f      /* seek gives up (FAULT) after this far */

/* ---------------- Driver signal wiring ---------------- */
/* Common-anode: PUL+, DIR+, EN+ to the Nucleo 5 V pin; PUL-, DIR-, EN- to the MCU pins,
 * which are open-drain (pin LOW = opto on = signal active). Pins must be 5 V tolerant (FT). */
#define DRV_OPEN_DRAIN      1U
#define DIR_AWAY_ACTIVE     1U          /* 1: DIR opto ON (pin low) moves away from home. Flip if reversed */
#define DRV_EN_USED         0U          /* 1 only if EN- is wired to EN_PIN. Driver EN active = outputs OFF */
#define DRV_DISABLE_IN_FAULT 1U         /* release motor current in FAULT (needs DRV_EN_USED) */

/* ---------------- Pins (see PINOUT.md) ---------------- */
/* STEP: GPIO pulsed from the TIM3 interrupts (original wiring, PB3 / D3) */
#define STEP_PORT           GPIOB
#define STEP_PIN            3U          /* D3 */
#define DIR_PORT            GPIOB
#define DIR_PIN             5U          /* D4 */
#define EN_PORT             GPIOB
#define EN_PIN              10U         /* D6, only used when DRV_EN_USED = 1 */
/* MS1-MS3: this driver sets microstepping on DIP switches, no MCU pins.
 * MSTEP <n> only changes the firmware's steps/mm: set the DIPs to match. */

/* 1 = both NC switches wired. 0 = no switches: limits read "closed", HOME just zeroes
 * at the current spot (same as the blue button). Soft limits still apply. */
#define LIMITS_INSTALLED    1U

/* Limit switches, NC to GND, internal pull-up: tripped or broken wire = HIGH */
#define LIMIT_PORT          GPIOC
#define HOME_PIN            0U          /* PC0 / A5, EXTI0 */
#define FAR_PIN             1U          /* PC1 / A4, EXTI1 */

#define LD2_PIN             5U          /* PA5, on when in FAULT */
#define BTN_PIN             13U         /* PC13 blue button: clears a FAULT */
#define BTN_DEBOUNCE_US     250000UL

/* Fixed by the project: encoder PA0/PA1 TIM2, USART2 PA2/PA3, I2C1 PB8/PB9,
 * USART3 PC4/PC5. Reserved for P2 trigger-in: PB6 / D10 (TIM4_CH1), left free. */

/* ---------------- Host link (USART2 through ST-Link) ---------------- */
#define UART_BAUD           460800UL
#define CMD_BUF_LEN         80U         /* longest command line */
#define TX_BUF_LEN          4096U       /* interrupt-driven TX ring */

/* ---------------- Telemetry ---------------- */
/* 200 Hz default: a T line is about 32 bytes, so 6.4 kB/s, 14 % of the 46 kB/s link.
 * One sample per 5 ms is 0.25 mm of travel at 50 mm/s, well inside the 0.6 mm budget,
 * and 5 counts per sample at 10 mm/s for the count-difference velocity estimate. */
#define TELEM_DEFAULT_HZ    200U
#define TELEM_MAX_HZ        1000U       /* 1 kHz * 46 B worst case = 46 kB/s, the link limit */
#define TELEM_TICK_HZ       10000UL     /* TIM6 tick, ARR = TICK/rate - 1 */
#define TELEM_BUF_LEN       128U        /* samples; 640 ms at 200 Hz */

/* ---------------- OLED (SSD1306 on I2C1) ---------------- */
#define OLED_ADDR           0x3CU       /* 0x3D on some modules (jumper on the back) */
#define I2C_TIMING          0x00702991UL /* 400 kHz from 80 MHz PCLK1. 100 kHz: 0x10909CEC */
#define I2C_TIMEOUT_US      2000UL      /* per byte at init, and for a stuck transfer */
#define OLED_PERIOD_US      200000UL    /* new frame 5 times a second */
#define OLED_VEL_WINDOW_US  100000UL    /* displayed velocity: count difference over 100 ms */
#define OLED_COL_OFFSET     0U          /* 2 for SH1106-based 1.3" modules */

/* ---------------- Link to P2 (USART3 PC4 TX, PC5 RX) ---------------- */
#define LINK_BAUD           115200UL
#define LINK_LINE_LEN       32U
#define LINK_TX_LEN         256U

/* ---------------- NVIC priorities (lower = more urgent) ---------------- */
#define PRIO_LIMIT          0U          /* EXTI0, EXTI1 */
#define PRIO_STEP           1U          /* TIM3 */
#define PRIO_SAMPLE         2U          /* TIM6 */
#define PRIO_LINK           3U          /* USART3: answers POS? inside the ISR */
#define PRIO_UART           4U          /* USART2 */
#define PRIO_BUTTON         5U          /* EXTI15_10 */

#endif /* CONFIG_H */
