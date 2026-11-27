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
#define GESTURE_PITCH_SIGN        (-1.0f)  /* bench test 2026-11-24: both axes were reversed */
#define GESTURE_ROLL_SIGN         (-1.0f)
/* 1: the MPU6050 sits on the glove turned 90 deg (its Y axis runs along the
 * fingers, its X axis across the hand). Bench test 2026-11-24: with 0, fingers
 * down gave RIGHT and fingers up gave LEFT. 0: X along the fingers (as drawn). */
#define GESTURE_SWAP_AXES            1

/* ---- Filtering and calibration (Lec 4) ---------------------------------- */
#define GESTURE_EWMA_ALPHA        (0.3f)  /* S = a*Y + (1 - a)*S_prev  [PROPOSED]    */
#define GESTURE_CAL_TIME_MS       3000U  /* hold the hand level this long at start-up */
#define GESTURE_CAL_SAMPLES       (GESTURE_CAL_TIME_MS / SENSOR_PERIOD_MS)  /* = 150 readings */
#define GESTURE_DEBOUNCE_COUNT       2U   /* same class this many readings in a row  */

/* ---- Radio packet --------------------------------------------------------- */
#define GLOVE_SPEED_PCT             60U   /* [PROPOSED] speed field sent to the robot */

/* ---- RTOS event bits in linkEvents (spec 4.4) --------------------------- */
#define TX_OK_EVENT             (1U << 0)   /* last send was ACKed               */
#define TX_FAIL_EVENT           (1U << 1)   /* last send failed                  */

/* ---- Fail-safe and deadlines (spec 4.9) --------------------------------- */
#define GESTURE_NO_DATA_MS         60U      /* no angles this long -> STOP (D-037) */
#define SEND_DEADLINE_MS            5U      /* relative deadlines D for the miss   */
#define SENSOR_DEADLINE_MS        SENSOR_PERIOD_MS  /* counters (S7)             */
#define GESTURE_DEADLINE_MS        20U
#define LED_DEADLINE_MS           100U
#define LED_REPORT_PERIODS         50U      /* print miss counters every 5 s (debug) */
#define LED_STATS_PERIODS         100U      /* print run-time stats every 10 s (DEBUG_STATS) */
#define NRF24_RETRY_MS           1000U      /* retry a failed radio init this often */
/* Radio IRQ wait in RTOS ticks, rounded up from the driver's microseconds. */
#define NRF24_TX_TIMEOUT_MS       ((NRF24_TX_TIMEOUT_US + 999U) / 1000U)

/* ---- Build switches ------------------------------------------------------ */
#define DEBUG_PRINT                 1       /* 0 for timing runs: no UART output   */
#define DEBUG_STATS                 0       /* 1: FreeRTOS run-time stats (TIM5)   */
/* 1: Gesture_Task prints the filtered angles, the class and the command sent,
 * for tuning the thresholds and axis signs. Needs DEBUG_PRINT. Set 0 for
 * timing runs and the demo (each line holds the UART for about 5 ms). */
#define DEBUG_ANGLES                1
#define ANGLES_PRINT_EVERY          5U      /* print every 5th reading = every 100 ms */
/* 1: Send_Task blocks on txSemaphore, released by the PB10 radio IRQ (D-036).
 * 0: it polls the radio with NRF24_Send() instead (fallback, D-043). */
#define USE_TX_IRQ                  1

/* ---- Radio link selection ---------------------------------------------- */
/* 1: XBee in transparent mode on USART1 (PA9 TX -> XBee DIN, PA10 RX <- XBee
 *    DOUT, 9600 8N1: the lab's Series 1 radios), 5-byte frames from
 *    link_frame.h (D-047, D-048).
 * 0: nRF24L01 on SPI2, exactly as before. Must match on both boards. */
#define LINK_USE_XBEE               1
/* At 9600 baud one byte is ~1.04 ms, so a 5-byte frame takes ~5.2 ms. */
#define XBEE_TX_TIMEOUT_MS          8U      /* bound on the blocking UART send         */
#define XBEE_SEND_DEADLINE_MS       8U      /* Send_Task's D in XBee mode (D-048)      */
/* 1: at boot, put the XBee in command mode, log its PAN ID / channel / MY / DL,
 * then set PAN ID and channel to XBEE_PAN_ID / XBEE_CHANNEL and DH/DL = 0/FFFF
 * (broadcast) WITHOUT saving (no ATWR); a power cycle restores the radio's own
 * settings. */
#define XBEE_SET_BROADCAST          1
/* 1: also set PAN ID / channel to XBEE_PAN_ID / XBEE_CHANNEL at boot. 0: keep
 * the radio's saved PAN ID and channel (the network it shared with the other
 * lab radios) and only switch it to broadcast. The car cannot change its radio
 * (receive-only wiring), so the glove must stay on the car radio's network (D-050). */
#define XBEE_FORCE_NETWORK          0
/* Network used when XBEE_FORCE_NETWORK is 1 (AT commands, not saved; D-049).
 * Series 1 XBees only hear each other on the same PAN ID AND channel. */
#define XBEE_PAN_ID              "1171"     /* ATID: the lab pair's PAN (simon-says D51) */
#define XBEE_CHANNEL             "C"        /* ATCH: the factory default channel 0x0C    */
#define XBEE_GUARD_MS            1100U      /* AT guard time: silence before/after +++ (GT = 1 s) */
#define XBEE_AT_REPLY_MS          200U      /* wait for an AT command's reply line     */
#define XBEE_AT_POLL_MS            10U      /* one blocking read attempt               */

/* ---- Compile-time sanity checks ----------------------------------------- */
_Static_assert(GESTURE_THRESHOLD_CDEG >= GESTURE_DEADZONE_CDEG,
               "a move threshold inside the dead zone makes no sense");
_Static_assert(GESTURE_THRESHOLD_CDEG < 9000, "tilt threshold must be below 90 deg");
/* GESTURE_EWMA_ALPHA must be in (0, 1]; a float cannot go in _Static_assert,
 * so tests/host/test_gesture_logic.c checks it. */
_Static_assert(GESTURE_CAL_SAMPLES > 0U, "calibration needs at least one sample");
_Static_assert(GESTURE_CAL_SAMPLES <= UINT16_MAX, "BiasCal_t.count is 16-bit");
_Static_assert(GESTURE_DEBOUNCE_COUNT >= 1U, "debounce needs at least one reading");
_Static_assert(GLOVE_SPEED_PCT <= 100U, "speed is a percentage");
_Static_assert(GESTURE_NO_DATA_MS > SENSOR_PERIOD_MS, "no-data timeout must cover a missed sample");
_Static_assert(XBEE_TX_TIMEOUT_MS <= XBEE_SEND_DEADLINE_MS, "UART send must fit in Send_Task's deadline");
_Static_assert(XBEE_TX_TIMEOUT_MS > 6U, "a 5-byte frame takes ~5.2 ms at 9600 baud");

#endif /* APP_CONFIG_H */
