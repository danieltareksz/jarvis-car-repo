/**
 * @file    robot_bringup.h
 * @brief   Bench tests for the robot's actuators, run once before the RTOS starts.
 *
 * Temporary: call from main.c (USER CODE BEGIN 2, after Actuators_Init) while
 * bringing the hardware up, then remove the call. Uses HAL_Delay, which is
 * fine here because the scheduler has not started yet.
 * The IWDG is already running at this point, so the bench code refreshes it
 * itself (waits are split into 100 ms pieces). When a step finishes, the board
 * holds there (safe state, scheduler never started) until RESET is pressed.
 *
 * Choose the step with BRINGUP_STEP:
 *   1 = UART hello + servo held at SERVO_CENTER_US (check the wheels are straight)
 *   2 = servo sweep between SERVO_MIN_US and SERVO_MAX_US (wheels off the ground)
 *   3 = drive motor FORWARD / STOP / BACKWARD / STOP at 50 % (wheels off the ground)
 *   4 = HC-SR04: print the distance and the obstacle flag every 60 ms for ~15 s
 *   5 = nRF24L01: init as receiver, print the registers, then print every
 *       packet received for ~30 s
 * Steps 1-3 run in Bringup_RobotActuators(), steps 4-5 in Bringup_RobotSensors();
 * main.c can call both, each one does nothing for the other's steps.
 */
#ifndef ROBOT_BRINGUP_H
#define ROBOT_BRINGUP_H

#include "main.h"

#ifndef BRINGUP_STEP
#define BRINGUP_STEP 1
#endif

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
/** Run the bench test selected by BRINGUP_STEP, printing progress on huart. */
void Bringup_RobotActuators(UART_HandleTypeDef *huart);
#endif

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED) && defined(HAL_SPI_MODULE_ENABLED)
/**
 * Steps 4-5. Step 4 needs HCSR04_Init(&htim2, TIM_CHANNEL_1) first and a
 * HAL_TIM_IC_CaptureCallback() that calls HCSR04_OnCapture(htim).
 * Step 5 calls NRF24_Init(hspi, NRF24_ROLE_RX) itself.
 */
void Bringup_RobotSensors(UART_HandleTypeDef *huart, SPI_HandleTypeDef *hspi);
#endif

#endif /* ROBOT_BRINGUP_H */
