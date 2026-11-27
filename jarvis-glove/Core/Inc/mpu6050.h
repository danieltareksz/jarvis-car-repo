#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "main.h"
#include "gesture_logic.h"

#define MPU6050_ADDR_7BIT 0x68U
#define MPU6050_ADDR_HAL (MPU6050_ADDR_7BIT << 1)
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1 0x6BU
#define MPU6050_REG_WHO_AM_I 0x75U
#define MPU6050_PWR_WAKE 0x00U
#define MPU6050_ACCEL_FS_2G 0x00U
#define MPU6050_ACCEL_BYTES 6U

#define MPU6050_WHO_AM_I_VALUE 0x68U
#define MPU6500_WHO_AM_I_VALUE 0x70U
#define MPU9250_WHO_AM_I_VALUE 0x71U
#define MPU9255_WHO_AM_I_VALUE 0x73U

#define MPU6050_I2C_TIMEOUT_MS 2U
#define MPU6050_READY_TRIALS 3U

typedef enum {
    MPU6050_OK = 0,
    MPU6050_ERR_NOT_READY,
    MPU6050_ERR_I2C,
    MPU6050_ERR_WHO_AM_I,
    MPU6050_ERR_PARAM
} MPU6050_Status_t;

#ifdef HAL_I2C_MODULE_ENABLED
MPU6050_Status_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
#endif

MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value);
MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out);

#endif
