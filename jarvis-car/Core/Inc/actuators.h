#ifndef ACTUATORS_H
#define ACTUATORS_H

#include "main.h"
#include "drive_logic.h"

#ifdef HAL_TIM_MODULE_ENABLED
void Actuators_Init(TIM_HandleTypeDef *htim_drive, uint32_t drive_channel,
                    TIM_HandleTypeDef *htim_servo, uint32_t servo_channel);
#endif

void Actuators_Apply(const DriveOutputs_t *out);
void Actuators_SafeState(void);

#endif
