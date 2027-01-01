#include "HWT101.h"

HAL_StatusTypeDef HWT101_Init(void)
{
    return HWT101_ResetYaw();
}

//yaw是偏航的意思
HAL_StatusTypeDef HWT101_ReadYaw(float *yaw)
{
    uint8_t data[2];
    int16_t raw;
    HAL_StatusTypeDef status;

    // 读取航向角寄存器
    status = HAL_I2C_Mem_Read(&hi2c1,
                              HWT101_I2C_ADDR,
                              HWT101_REG_YAW,
                              I2C_MEMADD_SIZE_8BIT,
                              data, 2, 10);

    if (status != HAL_OK)
        return status;

    // 拼接高低字节
    raw = (int16_t)((data[1] << 8) | data[0]);

    // 转换为实际角度，单位：°
    *yaw = raw * HWT101_YAW_SCALE;

    return HAL_OK;
}

// GyroZ是Gyroscope Z-axis的缩写，意思是z轴陀螺仪
HAL_StatusTypeDef HWT101_ReadGyroZ(float *gyro_z)
{
    uint8_t data[2];
    int16_t raw;
    HAL_StatusTypeDef status;

    // 读取角速度寄存器
    status = HAL_I2C_Mem_Read(&hi2c1,
                              HWT101_I2C_ADDR,
                              HWT101_REG_GYRO_Z,
                              I2C_MEMADD_SIZE_8BIT,
                              data, 2, 10);

    if (status != HAL_OK)
        return status;

    // 拼接高低字节
    raw = (int16_t)((data[1] << 8) | data[0]);

    // 转换为实际角速度，单位：°/s
    *gyro_z = raw * HWT101_GYRO_SCALE;

    return HAL_OK;
}

// 清零航向角
HAL_StatusTypeDef HWT101_ResetYaw(void)
{
    uint8_t data[2];
    HAL_StatusTypeDef status;

    // 解锁寄存器
    data[0] = HWT101_KEY_UNLOCK & 0xFF;
    data[1] = HWT101_KEY_UNLOCK >> 8;

    status = HAL_I2C_Mem_Write(&hi2c1,
                               HWT101_I2C_ADDR,
                               HWT101_REG_KEY,
                               I2C_MEMADD_SIZE_8BIT,
                               data, 2, 10);

    if (status != HAL_OK)
        return status;

    // 航向角清零
    data[0] = HWT101_YAW_RESET & 0xFF;
    data[1] = HWT101_YAW_RESET >> 8;

    status = HAL_I2C_Mem_Write(&hi2c1,
                               HWT101_I2C_ADDR,
                               HWT101_REG_YAW_RESET,
                               I2C_MEMADD_SIZE_8BIT,
                               data, 2, 10);

    return status;
}
