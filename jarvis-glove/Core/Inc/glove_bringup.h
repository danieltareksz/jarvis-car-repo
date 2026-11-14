/**
 * @file    glove_bringup.h
 * @brief   Bench tests for the glove, run once before the RTOS starts.
 *
 * Temporary: call from main.c (USER CODE BEGIN 2) while bringing the
 * hardware up, then remove the call. Uses HAL_Delay, which is fine here
 * because the scheduler has not started yet.
 *
 * Choose the step with BRINGUP_STEP:
 *   1 = UART hello + I2C1 address scan (Lab 3) + MPU6050 WHO_AM_I and wake
 *   2 = calibrate (hold the hand level), then print the filtered pitch/roll,
 *       the class and the debounced command every 100 ms for ~20 s
 *   3 = as step 2, plus send the debounced command over the nRF24 every
 *       50 ms for ~30 s (run robot bring-up step 5 on the other board)
 * Steps 1-2 run in Bringup_Glove(), step 3 in Bringup_GloveRadio();
 * main.c can call both, each one does nothing for the other's steps.
 */
#ifndef GLOVE_BRINGUP_H
#define GLOVE_BRINGUP_H

#include "main.h"

#ifndef BRINGUP_STEP
#define BRINGUP_STEP 1
#endif

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
/** Steps 1-2, printing on huart. */
void Bringup_Glove(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c);
#endif

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED) && defined(HAL_SPI_MODULE_ENABLED)
/** Step 3: gestures sent over the radio (NRF24_Init as transmitter, PA minimum). */
void Bringup_GloveRadio(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi);
#endif

#endif /* GLOVE_BRINGUP_H */
