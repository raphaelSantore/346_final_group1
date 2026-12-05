#ifndef CONFIG_H
#define CONFIG_H

#define CPU_HZ            80000000UL

#define STEP_PIN          3U
#define DIR_PIN           5U

#define HOME_PIN          0U
#define FAR_PIN           1U

#define HOME_DIR          0U
#define AWAY_DIR          1U

#define MICROSTEP         16U
#define FULL_STEPS_REV    200U
#define STEPS_PER_REV     (FULL_STEPS_REV * MICROSTEP)

#define TEST_RATE_SPS     (200U * MICROSTEP)
#define HOMING_RATE_SPS   (100U * MICROSTEP)
#define TRAVEL_STEPS      (2U * STEPS_PER_REV)
#define BACKOFF_STEPS     (100U * MICROSTEP)

#define MOVE_VSTART_SPS   (50U * MICROSTEP)
#define MOVE_VMAX_SPS     (200U * MICROSTEP)
#define MOVE_ACCEL_SPS2   (4U * STEPS_PER_REV)

#endif