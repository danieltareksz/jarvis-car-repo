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
/* Raised from 20/25 cm (D-051): at 100 % duty the car coasts too far after
 * the stop (up to ~0.11 s detection latency, and STOP lets the motor coast). */
#define OBSTACLE_SET_CM           40U   /* set OBSTACLE below this distance      */
#define OBSTACLE_CLEAR_CM         50U   /* clear OBSTACLE above this distance    */

/* ---- HC-SR04 ultrasonic sensor (TRIG = PA1, ECHO = TIM2 CH1 on PA0) ----- */
/* TIM2 counts 1 us per tick (PSC 79), so captured widths are in microseconds. */
#define HCSR04_TRIG_PULSE_US      12U   /* datasheet needs >= 10 us, small margin */
#define ECHO_US_PER_CM            58U   /* round trip at ~343 m/s: cm = us / 58   */
#define ECHO_MAX_US            38000U   /* >= 38 ms is the "nothing in range" pulse */
#define ECHO_DISTANCE_CLEAR   UINT32_MAX /* distance reported when nothing is seen */

/* ---- Drive motor (L298N channel A on TIM3 CH1, 1 kHz) ------------------ */
#define DRIVE_DUTY_PCT           100U   /* full duty: 4xAA minus the L298N drop leaves ~4 V */
#define DRIVE_DUTY_MAX_PCT       100U

/* ---- Steering servo (TIM4 CH1, 50 Hz, 1 us per count) ------------------- */
/* Centre measured on the bench 18/11/2026 (DECISIONS.md D-042): with the
 * horn as fitted (pointing left), 1860 us puts it square to the servo body.
 * Steering swing widened from +/-140 us (~14 deg) to +/-300 us (~30 deg) on
 * 25/11 (D-051). If the wheels hit their stops (servo buzzes / stalls at full
 * lock), lower SERVO_STEER_US. */
#define SERVO_CENTER_US         1860U   /* wheels straight (measured)            */
#define SERVO_STEER_US           300U   /* [TUNE] swing each side of centre      */
#define SERVO_LEFT_US           (SERVO_CENTER_US - SERVO_STEER_US)  /* 1560; swap with RIGHT */
#define SERVO_RIGHT_US          (SERVO_CENTER_US + SERVO_STEER_US)  /* 2160  if LEFT goes right */
/* Hard limits every pulse is clamped to: exactly the two steering positions. */
#define SERVO_MIN_US            SERVO_LEFT_US
#define SERVO_MAX_US            SERVO_RIGHT_US
/* What the MG996R accepts at all (its datasheet range); a safety net only. */
#define SERVO_ABS_MIN_US         500U
#define SERVO_ABS_MAX_US        2500U

/* ---- RTOS event bits in robotEvents (spec 4.4, 4.9 S6) ------------------ */
#define OBSTACLE_EVENT          (1U << 0)   /* set by Distance_Task              */
#define CONNECTION_LOST_EVENT   (1U << 1)   /* set by Motor_Task                 */
#define ALIVE_RECEIVE           (1U << 2)   /* watchdog check-ins (D-039):        */
#define ALIVE_DISTANCE          (1U << 3)   /*   each task sets its bit per pass, */
#define ALIVE_LED               (1U << 4)   /*   Motor_Task clears them           */
#define ALIVE_ALL               (ALIVE_RECEIVE | ALIVE_DISTANCE | ALIVE_LED)
#define RECEIVE_ALIVE_MS          100U      /* Receive_Task wakes at least this often */

/* ---- Relative deadlines D (ms) for the miss counters (spec 4.9 S7) ----- */
#define RECEIVE_DEADLINE_MS         5U
#define MOTOR_DEADLINE_MS          50U
#define DISTANCE_DEADLINE_MS       60U
#define LED_DEADLINE_MS           100U
#define LED_REPORT_PERIODS         50U      /* print miss counters every 5 s (debug) */
#define RX_REPORT_PERIODS          10U      /* print radio packets/s every 1 s (debug) */
#define LED_STATS_PERIODS         100U      /* print run-time stats every 10 s (DEBUG_STATS) */
#define NRF24_RETRY_MS           1000U      /* retry a failed radio init this often */

/* ---- Build switches ------------------------------------------------------ */
#define DEBUG_PRINT                 1       /* 0 for timing runs: no UART output   */
#define DEBUG_STATS                 0       /* 1: FreeRTOS run-time stats (TIM2)   */
/* 1: Distance_Task wakes on echoSemaphore, released by the capture ISR (D-038).
 * 0: it waits the fixed DISTANCE_ECHO_WAIT_MS instead (fallback, D-043). */
#define USE_ECHO_SEMAPHORE          1

/* ---- Radio link selection ---------------------------------------------- */
/* 1: XBee in transparent mode on USART1 (PA9 TX -> XBee DIN, PA10 RX <- XBee
 *    DOUT, 9600 8N1: the lab's Series 1 radios), 5-byte frames from
 *    link_frame.h (D-047, D-048).
 * 0: nRF24L01 on SPI2, exactly as before. Must match on both boards. */
#define LINK_USE_XBEE               1
/* 1: Receive_Task puts the car's XBee in command mode at boot, logs its
 * settings and sets PAN ID / channel to XBEE_PAN_ID / XBEE_CHANNEL (not saved).
 * It keeps checking in with the watchdog meanwhile (~2.3 s).
 * NEEDS PA9 -> XBee DIN. The car is wired receive-only (DOUT -> PA10 only),
 * so this is 0: the car's radio keeps its saved settings (D-050). */
#define XBEE_SET_NETWORK            0
#define XBEE_GUARD_MS            1100U      /* AT guard time: silence before/after +++ (GT = 1 s) */
#define XBEE_AT_REPLY_MS          200U      /* wait for an AT command's reply line     */
#define XBEE_AT_POLL_MS            10U      /* one blocking read attempt               */
/* Network both radios are put on at boot (AT commands, not saved; D-049).
 * Series 1 XBees only hear each other on the same PAN ID AND channel. */
#define XBEE_PAN_ID              "1171"     /* ATID: the lab pair's PAN (simon-says D51) */
#define XBEE_CHANNEL             "C"        /* ATCH: the factory default channel 0x0C    */

/* ---- Compile-time sanity checks ----------------------------------------- */
_Static_assert(OBSTACLE_CLEAR_CM > OBSTACLE_SET_CM, "hysteresis needs CLEAR > SET");
_Static_assert(SERVO_MIN_US <= SERVO_CENTER_US && SERVO_CENTER_US <= SERVO_MAX_US,
               "servo centre must be inside the limits");
_Static_assert(SERVO_MIN_US >= SERVO_ABS_MIN_US && SERVO_MAX_US <= SERVO_ABS_MAX_US,
               "servo limits must stay inside the MG996R's 500-2500 us range");
_Static_assert(SERVO_STEER_US < SERVO_CENTER_US, "steering swing must not underflow");
_Static_assert(DRIVE_DUTY_PCT <= DRIVE_DUTY_MAX_PCT, "duty is a percentage");
_Static_assert(LINK_TIMEOUT_MS > MOTOR_TASK_TIMEOUT_MS, "timeout must exceed check period");
_Static_assert(HCSR04_TRIG_PULSE_US >= 10U, "HC-SR04 needs a TRIG pulse of at least 10 us");
_Static_assert(ECHO_MAX_US < (DISTANCE_ECHO_WAIT_MS * 1000U),
               "the longest echo must end before Distance_Task reads it");
_Static_assert(DISTANCE_ECHO_WAIT_MS < DISTANCE_PERIOD_MS, "echo wait must fit in the period");
_Static_assert(RECEIVE_ALIVE_MS < 400U, "check-in must be well inside the 500 ms IWDG");
_Static_assert(NRF24_RETRY_MS % RECEIVE_ALIVE_MS == 0U, "radio retry waits in check-in steps");
_Static_assert(XBEE_AT_POLL_MS < RECEIVE_ALIVE_MS, "XBee setup must keep checking in with the watchdog");

#endif /* APP_CONFIG_H */
