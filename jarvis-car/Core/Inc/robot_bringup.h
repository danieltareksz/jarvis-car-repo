#ifndef ROBOT_BRINGUP_H
#define ROBOT_BRINGUP_H

#include "main.h"

#ifndef BRINGUP_STEP
#define BRINGUP_STEP 1
#endif

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
void Bringup_RobotActuators(UART_HandleTypeDef *huart);
#endif

#if defined(HAL_TIM_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED) && defined(HAL_SPI_MODULE_ENABLED)
void Bringup_RobotSensors(UART_HandleTypeDef *huart, SPI_HandleTypeDef *hspi);
#endif

#endif
