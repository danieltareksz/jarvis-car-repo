#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define LINK_USE_XBEE 1
#define DEBUG_PRINT 1
#define DEBUG_STATS 0
#define USE_ECHO_SEMAPHORE 1
#define XBEE_SET_NETWORK 0

#define MOTOR_TASK_TIMEOUT_MS 50U
#define DISTANCE_PERIOD_MS 60U
#define DISTANCE_ECHO_WAIT_MS 40U
#define LED_PERIOD_MS 100U
#define LINK_TIMEOUT_MS 300U
#define RECEIVE_ALIVE_MS 100U
#define NRF24_RETRY_MS 1000U

#define RECEIVE_DEADLINE_MS 5U
#define MOTOR_DEADLINE_MS 50U
#define DISTANCE_DEADLINE_MS 60U
#define LED_DEADLINE_MS 100U

#define RX_REPORT_PERIODS 10U
#define LED_REPORT_PERIODS 50U
#define LED_STATS_PERIODS 100U

#define OBSTACLE_SET_CM 40U
#define OBSTACLE_CLEAR_CM 50U

#define HCSR04_TRIG_PULSE_US 12U
#define ECHO_US_PER_CM 58U
#define ECHO_MAX_US 38000U
#define ECHO_DISTANCE_CLEAR UINT32_MAX

#define DRIVE_DUTY_PCT 100U
#define DRIVE_DUTY_MAX_PCT 100U

#define SERVO_CENTER_US 1860U
#define SERVO_STEER_US 300U
#define SERVO_LEFT_US (SERVO_CENTER_US - SERVO_STEER_US)
#define SERVO_RIGHT_US (SERVO_CENTER_US + SERVO_STEER_US)
#define SERVO_MIN_US SERVO_LEFT_US
#define SERVO_MAX_US SERVO_RIGHT_US
#define SERVO_ABS_MIN_US 500U
#define SERVO_ABS_MAX_US 2500U

#define OBSTACLE_EVENT (1U << 0)
#define CONNECTION_LOST_EVENT (1U << 1)
#define ALIVE_RECEIVE (1U << 2)
#define ALIVE_DISTANCE (1U << 3)
#define ALIVE_LED (1U << 4)
#define ALIVE_ALL (ALIVE_RECEIVE | ALIVE_DISTANCE | ALIVE_LED)

#define XBEE_PAN_ID "1171"
#define XBEE_CHANNEL "C"
#define XBEE_GUARD_MS 1100U
#define XBEE_AT_REPLY_MS 200U
#define XBEE_AT_POLL_MS 10U

_Static_assert(OBSTACLE_CLEAR_CM > OBSTACLE_SET_CM, "hysteresis needs CLEAR > SET");
_Static_assert(SERVO_MIN_US <= SERVO_CENTER_US && SERVO_CENTER_US <= SERVO_MAX_US, "servo centre must be inside the limits");
_Static_assert(SERVO_MIN_US >= SERVO_ABS_MIN_US && SERVO_MAX_US <= SERVO_ABS_MAX_US, "servo limits must stay inside the MG996R's 500-2500 us range");
_Static_assert(SERVO_STEER_US < SERVO_CENTER_US, "steering swing must not underflow");
_Static_assert(DRIVE_DUTY_PCT <= DRIVE_DUTY_MAX_PCT, "duty is a percentage");
_Static_assert(LINK_TIMEOUT_MS > MOTOR_TASK_TIMEOUT_MS, "timeout must exceed check period");
_Static_assert(HCSR04_TRIG_PULSE_US >= 10U, "HC-SR04 needs a TRIG pulse of at least 10 us");
_Static_assert(ECHO_MAX_US < DISTANCE_ECHO_WAIT_MS * 1000U, "the longest echo must end before Distance_Task reads it");
_Static_assert(DISTANCE_ECHO_WAIT_MS < DISTANCE_PERIOD_MS, "echo wait must fit in the period");
_Static_assert(RECEIVE_ALIVE_MS < 400U, "check-in must be well inside the 500 ms IWDG");
_Static_assert(NRF24_RETRY_MS % RECEIVE_ALIVE_MS == 0U, "radio retry waits in check-in steps");
_Static_assert(XBEE_AT_POLL_MS < RECEIVE_ALIVE_MS, "XBee setup must keep checking in with the watchdog");

#endif
