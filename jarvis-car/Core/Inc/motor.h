/**
 * @file    motor.h
 * @brief   Rear drive motor on L298N channel A:
 *          ENA = PA6 (TIM3 CH1, 1 kHz), IN1 = PC0, IN2 = PC1 (Lab 4 PWM settings).
 */
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED
/** Remember the timer, stop the motor and start the PWM output at 0 %. */
void Motor_Init(TIM_HandleTypeDef *htim, uint32_t channel);
#endif

/** Set direction and duty (0-100 %). DRIVE_STOP or 0 % stops the motor. */
void Motor_Set(DriveDir_t dir, uint8_t duty_pct);

/** IN1 = IN2 = 0 and duty 0 %. */
void Motor_Stop(void);

#endif /* MOTOR_H */
