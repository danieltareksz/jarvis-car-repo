/**
 * @file    actuators.h
 * @brief   One place that drives the motor and the servo together.
 *
 * Motor_Task is the single writer of all actuator outputs (spec 4.6), so it
 * is the only task that calls Actuators_Apply() / Actuators_SafeState().
 */
#ifndef ACTUATORS_H
#define ACTUATORS_H

#include "main.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED
/**
 * Start both PWM outputs in the safe state (drive stopped, servo centred).
 * Call once in main.c before osKernelStart(), e.g.
 *   Actuators_Init(&htim3, TIM_CHANNEL_1, &htim4, TIM_CHANNEL_1);
 */
void Actuators_Init(TIM_HandleTypeDef *htim_drive, uint32_t drive_channel,
                    TIM_HandleTypeDef *htim_servo, uint32_t servo_channel);
#endif

/** Apply outputs computed by Drive_Compute(). */
void Actuators_Apply(const DriveOutputs_t *out);

/** Drive stopped and servo centred (power-up, link loss, errors). */
void Actuators_SafeState(void);

#endif /* ACTUATORS_H */
