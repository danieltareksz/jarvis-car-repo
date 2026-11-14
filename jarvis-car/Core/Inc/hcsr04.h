/**
 * @file    hcsr04.h
 * @brief   HC-SR04 ultrasonic sensor: TRIG = PA1 (US_TRIG), ECHO = PA0 on
 *          TIM2 CH1 input capture, both edges, 1 us per count (32-bit counter).
 *
 * How one measurement works (Distance_Task, every 60 ms):
 *   1. HCSR04_Trigger()          starts a new measurement and sends the TRIG pulse
 *   2. osDelay(DISTANCE_ECHO_WAIT_MS)
 *   3. HCSR04_ReadDistanceCm()   returns cm, or ECHO_DISTANCE_CLEAR
 *
 * HCSR04_OnCapture() is the interrupt side. It does not define the HAL
 * callback itself; HAL_TIM_IC_CaptureCallback() calls it (milestone 4).
 */
#ifndef HCSR04_H
#define HCSR04_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#ifdef HAL_TIM_MODULE_ENABLED
/** Remember the capture timer/channel and start input capture with interrupts. */
void HCSR04_Init(TIM_HandleTypeDef *htim, uint32_t channel);

/**
 * Interrupt side: call from HAL_TIM_IC_CaptureCallback(). Ignores other
 * timers and channels. Stores the echo width; no floats, no RTOS calls.
 */
void HCSR04_OnCapture(TIM_HandleTypeDef *htim);
#endif

/**
 * Start a new measurement: forget the previous echo, then drive US_TRIG high
 * for HCSR04_TRIG_PULSE_US (busy-wait on the TIM2 counter, about 12 us).
 */
void HCSR04_Trigger(void);

/**
 * True if a complete echo (rising and falling edge) arrived since the last
 * HCSR04_Trigger(); its width in us is written to *width_us.
 */
bool HCSR04_GetEchoWidthUS(uint32_t *width_us);

/** Distance in cm for the last trigger, or ECHO_DISTANCE_CLEAR (no echo / out of range). */
uint32_t HCSR04_ReadDistanceCm(void);

#endif /* HCSR04_H */
