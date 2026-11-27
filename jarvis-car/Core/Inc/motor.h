#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED
void Motor_Init(TIM_HandleTypeDef *htim, uint32_t channel);
#endif

void Motor_Set(DriveDir_t dir, uint8_t duty_pct);
void Motor_Stop(void);

#endif
