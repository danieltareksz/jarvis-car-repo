#ifndef GLOVE_BRINGUP_H
#define GLOVE_BRINGUP_H

#include "main.h"

#ifndef BRINGUP_STEP
#define BRINGUP_STEP 1
#endif

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED)
void Bringup_Glove(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c);
#endif

#if defined(HAL_I2C_MODULE_ENABLED) && defined(HAL_UART_MODULE_ENABLED) && defined(HAL_SPI_MODULE_ENABLED)
void Bringup_GloveRadio(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, SPI_HandleTypeDef *hspi);
#endif

#endif
