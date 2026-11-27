#ifndef HCSR04_H
#define HCSR04_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#ifdef HAL_TIM_MODULE_ENABLED
void HCSR04_Init(TIM_HandleTypeDef *htim, uint32_t channel);
void HCSR04_OnCapture(TIM_HandleTypeDef *htim);
#endif

void HCSR04_Trigger(void);
bool HCSR04_GetEchoWidthUS(uint32_t *width_us);
uint32_t HCSR04_ReadDistanceCm(void);

#endif
