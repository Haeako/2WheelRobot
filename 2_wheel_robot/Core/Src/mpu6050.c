#include "mpu6050.h"

static HAL_StatusTypeDef MPU6050_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg,uint8_t data)
{
    return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg, 1, &data, 1,100);
}

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t check;

    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1,100) != HAL_OK)
        return HAL_ERROR;

    if (check != 0x68)
        return HAL_ERROR;

    MPU6050_WriteReg(hi2c, PWR_MGMT_1, 0x00);
    MPU6050_WriteReg(hi2c, SMPRT_DIV, 0x07);
    MPU6050_WriteReg(hi2c, ACCEL_CONFIG_REG, 0x00);
    MPU6050_WriteReg(hi2c, GYRO_CONFIG_REG, 0x00);

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_Read_Data(I2C_HandleTypeDef *hi2c, MPUData *data)
{
    uint8_t buf[6];

    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, ACCEL_XOUT_H, 1, buf, 6, 100) != HAL_OK)
        return HAL_ERROR;

    data->Accel_Y_RAW = (int16_t)(buf[2] << 8 | buf[3]);
    data->Accel_Z_RAW = (int16_t)(buf[4] << 8 | buf[5]);

    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, GYRO_XOUT_H, 1, buf, 6, 100) != HAL_OK)
        return HAL_ERROR;

    int16_t gyro_raw = (int16_t)(buf[0] << 8 | buf[1]);
    data->Gyro_X = ((float)gyro_raw / 131.0f);
    return HAL_OK;
}

void MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, MPUData *data)
{
    const int N = 200;

    float sumGyro = 0;
    long sumY = 0;
    long sumZ = 0;

    for (int i = 0; i < N; i++)
    {
        MPU6050_Read_Data(hi2c, data);

        sumGyro += data->Gyro_X;
        sumY += data->Accel_Y_RAW;
        sumZ += data->Accel_Z_RAW;

        HAL_Delay(2);
    }

    data->Gyro_X_Offset = sumGyro / N;
    data->Accel_Y_Offset = sumY / N;
    data->Accel_Z_Offset = sumZ / N;
}
