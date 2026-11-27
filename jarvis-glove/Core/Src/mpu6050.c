/**
 * @file    mpu6050.c
 * @brief   MPU6050 accelerometer driver on I2C1. See mpu6050.h.
 */
#include "mpu6050.h"
#include <stdbool.h>

#ifdef HAL_I2C_MODULE_ENABLED

static I2C_HandleTypeDef *s_hi2c = NULL;

/* WHO_AM_I values of chips with the MPU6050 accelerometer register map. */
static const uint8_t k_known_ids[] = {
    MPU6050_WHO_AM_I_VALUE, MPU6500_WHO_AM_I_VALUE,
    MPU9250_WHO_AM_I_VALUE, MPU9255_WHO_AM_I_VALUE
};

static bool is_known_id(uint8_t who)
{
    for (uint32_t i = 0U; i < (sizeof(k_known_ids) / sizeof(k_known_ids[0])); i++) {
        if (who == k_known_ids[i]) {
            return true;
        }
    }
    return false;
}

static MPU6050_Status_t read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (s_hi2c == NULL) {
        return MPU6050_ERR_NOT_READY;
    }
    if (HAL_I2C_Mem_Read(s_hi2c, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT, buf, len,
                         MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;
    }
    return MPU6050_OK;
}

static MPU6050_Status_t write_reg(uint8_t reg, uint8_t value)
{
    if (s_hi2c == NULL) {
        return MPU6050_ERR_NOT_READY;
    }
    if (HAL_I2C_Mem_Write(s_hi2c, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U,
                          MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;
    }
    return MPU6050_OK;
}

MPU6050_Status_t MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t who = 0U;
    MPU6050_Status_t st;

    if (hi2c == NULL) {
        return MPU6050_ERR_PARAM;
    }
    s_hi2c = hi2c;

    if (HAL_I2C_IsDeviceReady(s_hi2c, MPU6050_ADDR_HAL, MPU6050_READY_TRIALS,
                              MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;                      /* nothing ACKs at 0x68 */
    }
    st = read_regs(MPU6050_REG_WHO_AM_I, &who, 1U);
    if (st != MPU6050_OK) {
        return st;
    }
    if (!is_known_id(who)) {
        return MPU6050_ERR_WHO_AM_I;
    }
    st = write_reg(MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_WAKE);
    if (st != MPU6050_OK) {
        return st;
    }
    return write_reg(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_2G);
}

MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value)
{
    if (value == NULL) {
        return MPU6050_ERR_PARAM;
    }
    return read_regs(MPU6050_REG_WHO_AM_I, value, 1U);
}

/* Two bytes, high byte first, as a signed 16-bit count. */
static int16_t be16(const uint8_t *b)
{
    return (int16_t)(uint16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
}

MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out)
{
    uint8_t b[MPU6050_ACCEL_BYTES];

    if (out == NULL) {
        return MPU6050_ERR_PARAM;
    }
    MPU6050_Status_t st = read_regs(MPU6050_REG_ACCEL_XOUT_H, b, MPU6050_ACCEL_BYTES);
    if (st != MPU6050_OK) {
        return st;                                   /* no data: *out untouched */
    }
    out->x = be16(&b[0]);
    out->y = be16(&b[2]);
    out->z = be16(&b[4]);
    return MPU6050_OK;
}

#else  /* I2C not enabled yet: apply code-docs/CUBEMX_SETUP.md (I2C1 on PB8/PB9) */
#warning "mpu6050.c compiled out: enable I2C1 (PB8 SCL / PB9 SDA, 100 kHz) in CubeMX (CUBEMX_SETUP.md section C.1)"
MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value) { (void)value; return MPU6050_ERR_NOT_READY; }
MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out) { (void)out; return MPU6050_ERR_NOT_READY; }
#endif
