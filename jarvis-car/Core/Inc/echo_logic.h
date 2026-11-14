/**
 * @file    echo_logic.h
 * @brief   Pure conversion from HC-SR04 echo width to distance.
 *
 * No HAL, no RTOS, unit-tested on a PC (tests/host). The obstacle decision
 * itself (20 cm set / 25 cm clear) is Drive_ObstacleUpdate() in drive_logic.h.
 */
#ifndef ECHO_LOGIC_H
#define ECHO_LOGIC_H

#include <stdint.h>
#include <stdbool.h>

/**
 * Distance in cm = width_us / ECHO_US_PER_CM (58), rounded down.
 * Returns ECHO_DISTANCE_CLEAR (UINT32_MAX) when there was no echo
 * (echo_ready false) or the width is >= ECHO_MAX_US (38 ms, the sensor's
 * "nothing in range" pulse). Both count as "no obstacle".
 */
uint32_t Echo_WidthToCm(bool echo_ready, uint32_t width_us);

#endif /* ECHO_LOGIC_H */
