/**
 * @file    app_config.h
 * @brief   Jarvis Glove: every tunable number in one place.
 *
 * Values come from the project spec (sections 4.5 and 4.7). Periods are in
 * milliseconds (1 RTOS tick = 1 ms). Angles are in centi-degrees
 * (1/100 degree, so 25.00 deg = 2500), the unit used in angleQueue.
 * Change a value here only together with the spec and the decision log.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* ---- Task timing (ms) --------------------------------------------------- */
#define SENSOR_PERIOD_MS            20U   /* Sensor_Task period                     */
#define LED_PERIOD_MS              100U   /* LED_Task period                        */
/* Send_Task heartbeat / queue timeout is RADIO_HEARTBEAT_MS in protocol.h.         */

/* ---- Gesture thresholds (centi-degrees) [TUNE on the glove, OQ-6] ------- */
#define GESTURE_DEADZONE_CDEG     1500    /* |pitch| and |roll| below 15 deg = STOP  */
#define GESTURE_THRESHOLD_CDEG    2500    /* tilt beyond 25 deg = a move command     */
/* No hysteresis on these thresholds: DECISIONS.md OQ-4 is still open.              */

/* Direction of the axes on the glove. Flip a sign to -1.0f if, on the bench,
 * tilting the fingers down gives BACKWARD or rolling right gives LEFT. */
#define GESTURE_PITCH_SIGN        (1.0f)
#define GESTURE_ROLL_SIGN         (1.0f)

/* ---- Filtering and calibration (Lec 4) ---------------------------------- */
#define GESTURE_EWMA_ALPHA        (0.3f)  /* S = a*Y + (1 - a)*S_prev  [PROPOSED]    */
#define GESTURE_CAL_SAMPLES         50U   /* level-hand readings averaged at start-up */
#define GESTURE_DEBOUNCE_COUNT       2U   /* same class this many readings in a row  */

/* ---- Radio packet --------------------------------------------------------- */
#define GLOVE_SPEED_PCT             60U   /* [PROPOSED] speed field sent to the robot */

/* ---- Compile-time sanity checks ----------------------------------------- */
_Static_assert(GESTURE_THRESHOLD_CDEG >= GESTURE_DEADZONE_CDEG,
               "a move threshold inside the dead zone makes no sense");
_Static_assert(GESTURE_THRESHOLD_CDEG < 9000, "tilt threshold must be below 90 deg");
/* GESTURE_EWMA_ALPHA must be in (0, 1]; a float cannot go in _Static_assert,
 * so tests/host/test_gesture_logic.c checks it. */
_Static_assert(GESTURE_CAL_SAMPLES > 0U, "calibration needs at least one sample");
_Static_assert(GESTURE_DEBOUNCE_COUNT >= 1U, "debounce needs at least one reading");
_Static_assert(GLOVE_SPEED_PCT <= 100U, "speed is a percentage");

#endif /* APP_CONFIG_H */
