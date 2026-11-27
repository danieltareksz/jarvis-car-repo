#include "mpu6050.h"
#include <stdbool.h>

#ifdef HAL_I2C_MODULE_ENABLED

static I2C_HandleTypeDef *i2c = NULL;

static const uint8_t known_ids[] = {
    MPU6050_WHO_AM_I_VALUE, MPU6500_WHO_AM_I_VALUE, MPU9250_WHO_AM_I_VALUE, MPU9255_WHO_AM_I_VALUE
};

static bool isKnownId(uint8_t who) {
    for(uint32_t i = 0; i < sizeof(known_ids) / sizeof(known_ids[0]); i++) {
        if(who == known_ids[i]) {return true;}
    }
    return false;
}

static MPU6050_Status_t readRegs(uint8_t reg, uint8_t *buf, uint16_t len) {
    if(i2c == NULL) {return MPU6050_ERR_NOT_READY;}
    if(HAL_I2C_Mem_Read(i2c, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT, buf, len, MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;
    }
    return MPU6050_OK;
}

static MPU6050_Status_t writeReg(uint8_t reg, uint8_t value) {
    if(i2c == NULL) {return MPU6050_ERR_NOT_READY;}
    if(HAL_I2C_Mem_Write(i2c, MPU6050_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;
    }
    return MPU6050_OK;
}

MPU6050_Status_t MPU6050_Init(I2C_HandleTypeDef *hi2c) {
    if(hi2c == NULL) {return MPU6050_ERR_PARAM;}
    i2c = hi2c;
    if(HAL_I2C_IsDeviceReady(i2c, MPU6050_ADDR_HAL, MPU6050_READY_TRIALS, MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return MPU6050_ERR_I2C;
    }

    uint8_t who = 0;
    MPU6050_Status_t st = readRegs(MPU6050_REG_WHO_AM_I, &who, 1U);
    if(st != MPU6050_OK) {return st;}
    if(!isKnownId(who)) {return MPU6050_ERR_WHO_AM_I;}
    st = writeReg(MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_WAKE);
    if(st != MPU6050_OK) {return st;}
    return writeReg(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_2G);
}

MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value) {
    if(value == NULL) {return MPU6050_ERR_PARAM;}
    return readRegs(MPU6050_REG_WHO_AM_I, value, 1U);
}

static int16_t be16(const uint8_t *b) {return (int16_t)(uint16_t)((b[0] << 8) | b[1]);}

MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out) {
    if(out == NULL) {return MPU6050_ERR_PARAM;}
    uint8_t b[MPU6050_ACCEL_BYTES];
    MPU6050_Status_t st = readRegs(MPU6050_REG_ACCEL_XOUT_H, b, MPU6050_ACCEL_BYTES);
    if(st != MPU6050_OK) {return st;}
    out->x = be16(&b[0]);
    out->y = be16(&b[2]);
    out->z = be16(&b[4]);
    return MPU6050_OK;
}

#else
#warning "mpu6050.c compiled out: enable I2C1 (PB8 SCL / PB9 SDA, 100 kHz) in CubeMX"
MPU6050_Status_t MPU6050_ReadWhoAmI(uint8_t *value) {return MPU6050_ERR_NOT_READY;}
MPU6050_Status_t MPU6050_ReadAccel(AccelRaw_t *out) {return MPU6050_ERR_NOT_READY;}
#endif
