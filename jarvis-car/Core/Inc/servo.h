#ifndef SERVO_H
#define SERVO_H

#include "main.h"

#ifdef HAL_TIM_MODULE_ENABLED
void Servo_Init(TIM_HandleTypeDef *htim, uint32_t channel);
#endif

void Servo_WritePulseUS(uint16_t pulse_us);
void Servo_Center(void);

#endif
