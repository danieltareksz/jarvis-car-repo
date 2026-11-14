/**
 * @file    mpu6050.h
 * @brief   MPU6050 accelerometer on I2C1 (PB6 SCL / PB7 SDA, 100 kHz, as in Labs 3 and 6).
 *
 * Only the accelerometer is used (+/-2 g, 16384 counts per g). Any I2C error
 * means "no data" (Lec 4): the read function returns an error and leaves the
 * output untouched, and Sensor_Task skips that sample.
 * No delays inside: every call is one short blocking I2C transfer, so tasks
 * can call it. Only Sensor_Task uses the sensor (no mutex needed).
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "main.h"
#include "gesture_logic.h"     /* AccelRaw_t */

/* ---- Device and registers (MPU-6000/6050 register map) ------------------- */
#define MPU6050_ADDR_7BIT        0x68U   /* AD0 low; 0x69 if AD0 is tied high */
#define MPU6050_ADDR_HAL         (MPU6050_ADDR_7BIT << 1)   /* HAL wants it shifted */
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_WHO_AM_I     0x75U
#define MPU6050_WHO_AM_I_VALUE   0x68U
#define MPU6050_PWR_WAKE         0x00U   /* clear SLEEP, internal 8 MHz clock */
#define MPU6050_ACCEL_FS_2G      0x00U   /* AFS_SEL = 0: +/-2 g               */
#define MPU6050_ACCEL_BYTES      6U      /* X, Y, Z, high byte first          */

/* ---- I2C timing ----------------------------------------------------------- */
#define MPU6050_I2C_TIMEOUT_MS   5U      /* a 6-byte read takes about 0.8 ms at 100 kHz */
#define MPU6050_READY_TRIALS     3U      /* HAL_I2C_IsDeviceReady attempts    */

typedef enum {
    MPU6050_OK = 0,
    MPU6050_ERR_NOT_READY,   /* MPU6050_Init() not called, or I2C1 not enabled  */
    MPU6050_ERR_I2C,         /* no ACK / bus error / timeout: no data           */
    MPU6050_ERR_WHO_AM_I,    /* answered, but WHO_AM_I is not 0x68              */
    MPU6050_ERR_PARAM
} MPU6050_Status_t;

#ifdef HAL_I2C_MODULE_ENABLED
/**
 * Check the device answers at 0x68 (HAL_I2C_IsDeviceReady, Lab 3 scanner),
 * check WHO_AM_I (0x75) == 0x68, wake it (0x6B = 0x00) and set +/-2 g.
 * Call once before the scheduler starts (main.c USER CODE BEGIN 2).
 */
MPU6050_Status_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
#endif

/** Read WHO_AM_I into *value (bring-up: shows what answered). */
MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value);

/** Read the raw accelerometer (6 bytes from 0x3B). On error *out is unchanged. */
MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out);

#endif /* MPU6050_H */
