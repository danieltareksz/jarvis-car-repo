/**
 * @file    robot_bringup.h
 * @brief   Bench tests for the robot's actuators, run once before the RTOS starts.
 *
 * Temporary: call from main.c (USER CODE BEGIN 2, after Actuators_Init) while
 * bringing the hardware up, then remove the call. Uses HAL_Delay, which is
 * fine here because the scheduler has not started yet.
 *
 * Choose the step with BRINGUP_STEP:
 *   1 = UART hello + servo centred at 1500 us and held (fit the horn now)
 *   2 = servo sweep between SERVO_MIN_US and SERVO_MAX_US (wheels off the ground)
 *   3 = drive motor FORWARD / STOP / BACKWARD / STOP at 50 % (wheels off the ground)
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

#endif /* ROBOT_BRINGUP_H */
