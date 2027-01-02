#include "chassis.h"
#include "motor.h"
#include <math.h>
#include "App_Usart.h"

// 根据编码器脉冲增量计算轮子线位移，单位：mm
static float Calculate_LinearDistance(int32_t pulse)
{
    return (float)pulse * 3.1415926f * WHEEL_DIAMETER / (ENCODER_LINES * REDUCTION_RATIO * FREQUENCY_FACTOR);
}

// 返回当前轮子累计路程
BaseType_t Chassis_GetWheelDistance(WheelDistance_t *distance)
{
    MotorPulses_t motorPulse;
    if (Usart_GetMAll(&motorPulse) != pdTRUE)
        return pdFALSE;
    distance->ds1 = Calculate_LinearDistance(motorPulse.m1);
    distance->ds2 = Calculate_LinearDistance(motorPulse.m2);
    distance->ds3 = Calculate_LinearDistance(motorPulse.m3);
    return pdTRUE;
}

// 万向平移
void Chassis_Move(int16_t vx, int16_t vy)
{
    float v1, v2, v3;
    v1 = -0.5f * vx + 0.8660254f * vy;
    v2 = -0.5f * vx - 0.8660254f * vy;
    v3 = vx;

    float max_speed = fmaxf(fabs(v1), fmaxf(fabs(v2), fabs(v3)));

    if (max_speed > MOTOR_SPD_MAX)
    {
        float scale = MOTOR_SPD_MAX / max_speed;

        v1 *= scale;
        v2 *= scale;
        v3 *= scale;
    }

    Motor_SetSpeed((int)roundf(v1), (int)roundf(v2), (int)roundf(v3));
}

// 全向运动，支持平移和自转同时进行
// vx：向右为正，单位 mm/s
// vy：向前为正，单位 mm/s
// omega：逆时针为正，单位 °/s
void Chassis_SetVelocity(float vx, float vy, float omega)
{
    // 自转产生的轮速
    float v0 = omega * DEG_TO_RAD * CHASSIS_RADIUS_MM;

    // 平移与自转叠加
    float v1 = -0.5f * vx + 0.8660254f * vy + v0;
    float v2 = -0.5f * vx - 0.8660254f * vy + v0;
    float v3 = vx + v0;

    // 找出最大轮速
    float max_speed = fmaxf(fabsf(v1),
                            fmaxf(fabsf(v2), fabsf(v3)));

    // 同比例限速，保持运动方向不变
    if (max_speed > MOTOR_SPD_MAX)
    {
        float scale = MOTOR_SPD_MAX / max_speed;

        v1 *= scale;
        v2 *= scale;
        v3 *= scale;
    }

    Motor_SetSpeed((int)roundf(v1),
                   (int)roundf(v2),
                   (int)roundf(v3));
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
