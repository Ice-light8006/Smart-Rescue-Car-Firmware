#include "motor.h"
#include "FreeRTOS.h"
#include "time.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

// 设置编码器线数
HAL_StatusTypeDef Motor_SetEncoderLines(uint16_t lines)
{
    char cmd[32];

    int len = snprintf(cmd, sizeof(cmd), "$mline:%u#", (unsigned)lines);

    if (len <= 0 || len >= (int)sizeof(cmd))
        return HAL_ERROR;

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100);
}

// 设置减速比
HAL_StatusTypeDef Motor_SetReductionRatio(uint16_t ratio)
{
    char cmd[32];

    int len = snprintf(cmd, sizeof(cmd), "$mphase:%u#", (unsigned)ratio);

    if (len <= 0 || len >= (int)sizeof(cmd))
        return HAL_ERROR;

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100);
}

// 设置死区补偿
HAL_StatusTypeDef Motor_SetDeadZone(uint16_t deadzone)
{
    char cmd[32];

    if (deadzone > 3600)
        return HAL_ERROR;

    int len = snprintf(cmd, sizeof(cmd), "$deadzone:%u#", (unsigned)deadzone);

    if (len <= 0 || len >= (int)sizeof(cmd))
        return HAL_ERROR;

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100);
}

// 设置轮径，单位 mm
HAL_StatusTypeDef Motor_SetWheelDiameter(float diameter)
{
    char cmd[32];

    if (!(diameter > 0))
        return HAL_ERROR;

    int len = snprintf(cmd, sizeof(cmd), "$wdiameter:%.2f#", diameter);

    if (len <= 0 || len >= (int)sizeof(cmd))
        return HAL_ERROR;

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100);
}

// 设置电机 PID 参数
HAL_StatusTypeDef Motor_SetPID(float kp, float ki, float kd)
{
    char cmd[64];

    int len = snprintf(cmd, sizeof(cmd), "$MPID:%.3f,%.3f,%.3f#", kp, ki, kd);

    if (len <= 0 || len >= (int)sizeof(cmd))
        return HAL_ERROR;

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, 100);
}

HAL_StatusTypeDef Motor_EnableMAllUpload(void)
{
    return HAL_UART_Transmit(&huart2, (const uint8_t *)MOTOR_UPLOAD_MALL_CMD,
                             MOTOR_UPLOAD_MALL_LEN, 100);
}

HAL_StatusTypeDef Motor_CloseUpload(void)
{
    return HAL_UART_Transmit(&huart2, (const uint8_t *)MOTOR_UPLOAD_OFF_CMD, MOTOR_UPLOAD_OFF_LEN, 100);
}

void Motor_Init(void)
{
    HAL_UART_Transmit(&huart2, MOTOR_STOP_CMD, MOTOR_STOP_LEN, HAL_MAX_DELAY);
    vTaskDelay(pdMS_TO_TICKS(20));
    HAL_UART_Transmit(&huart2, MOTOR_UPLOAD_OFF_CMD, MOTOR_UPLOAD_OFF_LEN, HAL_MAX_DELAY);
    vTaskDelay(pdMS_TO_TICKS(20));
    HAL_UART_Transmit(&huart2, MOTOR_READ_FLASH_CMD, MOTOR_READ_FLASH_LEN, HAL_MAX_DELAY);
    vTaskDelay(pdMS_TO_TICKS(300));
    Motor_EnableMAllUpload();
}

HAL_StatusTypeDef Motor_SetPWM(int m1, int m2, int m3)
{
    if (m1 > MOTOR_PWM_MAX)
        m1 = MOTOR_PWM_MAX;
    if (m1 < MOTOR_PWM_MIN)
        m1 = MOTOR_PWM_MIN;
    if (m2 > MOTOR_PWM_MAX)
        m2 = MOTOR_PWM_MAX;
    if (m2 < MOTOR_PWM_MIN)
        m2 = MOTOR_PWM_MIN;
    if (m3 > MOTOR_PWM_MAX)
        m3 = MOTOR_PWM_MAX;
    if (m3 < MOTOR_PWM_MIN)
        m3 = MOTOR_PWM_MIN;
    char cmd[64];
    int len = snprintf(cmd, sizeof(cmd), "$pwm:%d,%d,%d,%d#", m1 * MOTOR1_DIR, m2 * MOTOR2_DIR, m3 * MOTOR3_DIR, 0);

    if (len <= 0 || len >= (int)sizeof(cmd))
    {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, HAL_MAX_DELAY);
}

HAL_StatusTypeDef Motor_SetSpeed(int m1, int m2, int m3)
{
    if (m1 > MOTOR_SPD_MAX)
        m1 = MOTOR_SPD_MAX;
    if (m1 < MOTOR_SPD_MIN)
        m1 = MOTOR_SPD_MIN;
    if (m2 > MOTOR_SPD_MAX)
        m2 = MOTOR_SPD_MAX;
    if (m2 < MOTOR_SPD_MIN)
        m2 = MOTOR_SPD_MIN;
    if (m3 > MOTOR_SPD_MAX)
        m3 = MOTOR_SPD_MAX;
    if (m3 < MOTOR_SPD_MIN)
        m3 = MOTOR_SPD_MIN;
    char cmd[64];
    int len = snprintf(cmd, sizeof(cmd), "$spd:%d,%d,%d,%d#", m1 * MOTOR1_DIR, m2 * MOTOR2_DIR, m3 * MOTOR3_DIR, 0);

    if (len <= 0 || len >= (int)sizeof(cmd))
    {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(&huart2, (uint8_t *)cmd, len, HAL_MAX_DELAY);
}
