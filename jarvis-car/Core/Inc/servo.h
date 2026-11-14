/**
 * @file    servo.h
 * @brief   Steering servo on TIM4 CH1 (PB6), 50 Hz, 1 us per count (Lab 7 settings).
 */
#ifndef SERVO_H
#define SERVO_H

#include "main.h"

#ifdef HAL_TIM_MODULE_ENABLED
/** Remember the timer, centre the servo and start the PWM output. */
void Servo_Init(TIM_HandleTypeDef *htim, uint32_t channel);
#endif

/** Set the pulse width; always clamped to SERVO_MIN_US..SERVO_MAX_US. */
void Servo_WritePulseUS(uint16_t pulse_us);

/** Wheels straight (SERVO_CENTER_US). */
void Servo_Center(void);

#endif /* SERVO_H */
