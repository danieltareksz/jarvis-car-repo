/**
 * @file    app_config.h
 * @brief   Jarvis Car (robot): every tunable number in one place.
 *
 * Values come from the project spec. Periods and timeouts are in milliseconds
 * (1 RTOS tick = 1 ms); servo pulses are in microseconds (TIM4 counts 1 us).
 * Change a value here only together with the spec and the decision log.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>                     /* UINT32_MAX */

/* ---- Task timing (ms) --------------------------------------------------- */
#define MOTOR_TASK_TIMEOUT_MS     50U   /* Motor_Task queue wait / check period  */
#define DISTANCE_PERIOD_MS        60U   /* Distance_Task period (HC-SR04 >= 60)  */
#define DISTANCE_ECHO_WAIT_MS     40U   /* wait after TRIG before reading echo   */
#define LED_PERIOD_MS            100U   /* LED_Task period                       */
#define LINK_TIMEOUT_MS          300U   /* no valid command for this long = stop */

/* ---- Obstacle detection (cm), with hysteresis --------------------------- */
#define OBSTACLE_SET_CM           20U   /* set OBSTACLE below this distance      */
#define OBSTACLE_CLEAR_CM         25U   /* clear OBSTACLE above this distance    */

/* ---- HC-SR04 ultrasonic sensor (TRIG = PA1, ECHO = TIM2 CH1 on PA0) ----- */
/* TIM2 counts 1 us per tick (PSC 79), so captured widths are in microseconds. */
#define HCSR04_TRIG_PULSE_US      12U   /* datasheet needs >= 10 us, small margin */
#define ECHO_US_PER_CM            58U   /* round trip at ~343 m/s: cm = us / 58   */
#define ECHO_MAX_US            38000U   /* >= 38 ms is the "nothing in range" pulse */
#define ECHO_DISTANCE_CLEAR   UINT32_MAX /* distance reported when nothing is seen */

/* ---- Drive motor (L298N channel A on TIM3 CH1, 1 kHz) ------------------ */
#define DRIVE_DUTY_PCT            60U   /* [PROPOSED] fixed driving duty, tune   */
#define DRIVE_DUTY_MAX_PCT       100U

/* ---- Steering servo (TIM4 CH1, 50 Hz, 1 us per count) ------------------- */
#define SERVO_CENTER_US         1500U   /* wheels straight                       */
#define SERVO_LEFT_US           1333U   /* [TUNE] about 60 deg; swap with RIGHT  */
#define SERVO_RIGHT_US          1667U   /* [TUNE] about 120 deg  if LEFT goes right */
/* Hard limits every pulse is clamped to. Until the mechanical end stops are
 * measured on the built chassis (DECISIONS.md OQ-9), stay at 1500 +/- 167 us. */
#define SERVO_MIN_US            1333U
#define SERVO_MAX_US            1667U

/* ---- Compile-time sanity checks ----------------------------------------- */
_Static_assert(OBSTACLE_CLEAR_CM > OBSTACLE_SET_CM, "hysteresis needs CLEAR > SET");
_Static_assert(SERVO_MIN_US <= SERVO_CENTER_US && SERVO_CENTER_US <= SERVO_MAX_US,
               "servo centre must be inside the limits");
_Static_assert(SERVO_MIN_US >= 1000U && SERVO_MAX_US <= 2000U,
               "servo limits must stay inside the 1000-2000 us servo range");
_Static_assert(DRIVE_DUTY_PCT <= DRIVE_DUTY_MAX_PCT, "duty is a percentage");
_Static_assert(LINK_TIMEOUT_MS > MOTOR_TASK_TIMEOUT_MS, "timeout must exceed check period");
_Static_assert(HCSR04_TRIG_PULSE_US >= 10U, "HC-SR04 needs a TRIG pulse of at least 10 us");
_Static_assert(ECHO_MAX_US < (DISTANCE_ECHO_WAIT_MS * 1000U),
               "the longest echo must end before Distance_Task reads it");
_Static_assert(DISTANCE_ECHO_WAIT_MS < DISTANCE_PERIOD_MS, "echo wait must fit in the period");

#endif /* APP_CONFIG_H */
