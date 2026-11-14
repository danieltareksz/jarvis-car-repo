/**
 * @file    echo_logic.c
 * @brief   HC-SR04 echo width -> cm. See echo_logic.h. No HAL or RTOS calls here.
 */
#include "echo_logic.h"
#include "app_config.h"

uint32_t Echo_WidthToCm(bool echo_ready, uint32_t width_us)
{
    if (!echo_ready || (width_us >= ECHO_MAX_US)) {
        return ECHO_DISTANCE_CLEAR;              /* nothing seen = clear */
    }
    return width_us / ECHO_US_PER_CM;
}
