/*
 * mpu6050.h
 *
 *  Created on: Nov 29, 2025
 *      Author: Haeako
 */
#ifndef SRC_MPU6050_H_
#define SRC_MPU6050_H_

#include <stdint.h>
#include <math.h>
#include "stm32f4xx_hal.h"

/* ================= Registers ================= */

#define MPU6050_ADDR        (0x68 << 1)

#define PWR_MGMT_1          0x6B
#define SMPRT_DIV           0x19
#define ACCEL_CONFIG_REG    0x1C
#define ACCEL_XOUT_H        0x3B
#define GYRO_CONFIG_REG     0x1B
#define GYRO_XOUT_H         0x43
#define WHO_AM_I_REG        0x75

#define RAD_TO_DEG          57.2957795f

/* ================= Data structure ================= */

typedef struct
{
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;

    float   Gyro_X;

    int16_t Accel_Y_Offset;
    int16_t Accel_Z_Offset;
    float   Gyro_X_Offset;

} MPUData;

/* ================= API ================= */

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU6050_Read_Data(I2C_HandleTypeDef *hi2c, MPUData *data);
void MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, MPUData *data);

#endif
