#include "chassis.h"
#include "motor.h"
#include <math.h>
#include "App_Usart.h"

static MotorPulses_t motorPulse_pre;

// 根据编码器脉冲增量计算轮子线位移，单位：mm
static float Calculate_LinearDistance(int32_t pulse)
{
    return (float)pulse * 3.1415926f * WHEEL_DIAMETER / (ENCODER_LINES * REDUCTION_RATIO * FREQUENCY_FACTOR);
}

void Chassis_GetWheelDistance(WheelDistance_t *distance)
{
    *distance = (WheelDistance_t){0};
    static uint8_t initialized = 0;
    MotorPulses_t motorPulse;
    if (Usart_GetMAll(&motorPulse) != pdTRUE)
        return;
    if (!initialized)
    {
        motorPulse_pre = motorPulse;
        initialized = 1;
        return;
    }
    WheelDistance_t res;
    res.ds1 = Calculate_LinearDistance(motorPulse.m1 - motorPulse_pre.m1);
    res.ds2 = Calculate_LinearDistance(motorPulse.m2 - motorPulse_pre.m2);
    res.ds3 = Calculate_LinearDistance(motorPulse.m3 - motorPulse_pre.m3);
    *distance = res;
    motorPulse_pre = motorPulse;
}

// 万向平移
void Chassis_Move(int16_t vx, int16_t vy)
{
    float v1, v2, v3;
    v1 = -0.5f * vx + 0.8660254f * vy;
    v2 = -0.5f * vx - 0.8660254f * vy;
    v3 = vx;
    Motor_SetSpeed((int)v1, (int)v2, (int)v3);
}

// 前进
void Chassis_Forward(uint16_t speed)
{
    Chassis_Move((int16_t)0, (int16_t)speed);
}

// 后退
void Chassis_Backward(uint16_t speed)
{
    Chassis_Move((int16_t)0, (int16_t)-speed);
}

// 向左平移
void Chassis_MoveLeft(uint16_t speed)
{
    Chassis_Move((int16_t)-speed, (int16_t)0);
}

// 向右平移
void Chassis_MoveRight(uint16_t speed)
{
    Chassis_Move((int16_t)speed, (int16_t)0);
}

// 停止运动
void Chassis_Stop(void)
{
    Chassis_Move((int16_t)0, (int16_t)0);
}

// 原地自转，逆时针为正，顺时针为负
void Chassis_Rotate(float omega)
{
    // 角速度转换为轮缘线速度
    float v = omega * DEG_TO_RAD * CHASSIS_RADIUS_MM;

    int speed = (int)roundf(v);

    Motor_SetSpeed(speed, speed, speed);
}
