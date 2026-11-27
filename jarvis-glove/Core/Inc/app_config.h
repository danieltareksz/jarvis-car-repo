#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define LINK_USE_XBEE 1
#define DEBUG_PRINT 1
#define DEBUG_STATS 0
#define DEBUG_ANGLES 1
#define USE_TX_IRQ 1
#define XBEE_SET_BROADCAST 1
#define XBEE_FORCE_NETWORK 0

#define SENSOR_PERIOD_MS 20U
#define LED_PERIOD_MS 100U
#define GESTURE_NO_DATA_MS 60U
#define NRF24_RETRY_MS 1000U
#define NRF24_TX_TIMEOUT_MS ((NRF24_TX_TIMEOUT_US + 999U) / 1000U)

#define SEND_DEADLINE_MS 5U
#define SENSOR_DEADLINE_MS SENSOR_PERIOD_MS
#define GESTURE_DEADLINE_MS 20U
#define LED_DEADLINE_MS 100U

#define ANGLES_PRINT_EVERY 5U
#define LED_REPORT_PERIODS 50U
#define LED_STATS_PERIODS 100U

#define GESTURE_DEADZONE_CDEG 1500
#define GESTURE_THRESHOLD_CDEG 2500
#define GESTURE_PITCH_SIGN (-1.0f)
#define GESTURE_ROLL_SIGN (-1.0f)
#define GESTURE_SWAP_AXES 1

#define GESTURE_EWMA_ALPHA (0.3f)
#define GESTURE_CAL_TIME_MS 3000U
#define GESTURE_CAL_SAMPLES (GESTURE_CAL_TIME_MS / SENSOR_PERIOD_MS)
#define GESTURE_DEBOUNCE_COUNT 2U

#define GLOVE_SPEED_PCT 60U

#define TX_OK_EVENT (1U << 0)
#define TX_FAIL_EVENT (1U << 1)

#define XBEE_TX_TIMEOUT_MS 8U
#define XBEE_SEND_DEADLINE_MS 8U
#define XBEE_PAN_ID "1171"
#define XBEE_CHANNEL "C"
#define XBEE_GUARD_MS 1100U
#define XBEE_AT_REPLY_MS 200U
#define XBEE_AT_POLL_MS 10U

_Static_assert(GESTURE_THRESHOLD_CDEG >= GESTURE_DEADZONE_CDEG, "a move threshold inside the dead zone makes no sense");
_Static_assert(GESTURE_THRESHOLD_CDEG < 9000, "tilt threshold must be below 90 deg");
_Static_assert(GESTURE_CAL_SAMPLES > 0U, "calibration needs at least one sample");
_Static_assert(GESTURE_CAL_SAMPLES <= UINT16_MAX, "BiasCal_t.count is 16-bit");
_Static_assert(GESTURE_DEBOUNCE_COUNT >= 1U, "debounce needs at least one reading");
_Static_assert(GLOVE_SPEED_PCT <= 100U, "speed is a percentage");
_Static_assert(GESTURE_NO_DATA_MS > SENSOR_PERIOD_MS, "no-data timeout must cover a missed sample");
_Static_assert(XBEE_TX_TIMEOUT_MS <= XBEE_SEND_DEADLINE_MS, "UART send must fit in Send_Task's deadline");
_Static_assert(XBEE_TX_TIMEOUT_MS > 6U, "a 5-byte frame takes ~5.2 ms at 9600 baud");

#endif
