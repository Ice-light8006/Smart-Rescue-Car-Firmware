#include "gimbal.h"
#include "servo.h"

void Gimbal_Reset(void)
{
    Servo_Reset(K230_SERVO);
}

void Gimbal_SetAngle(int8_t angle)
{
    Servo_SetAngle(K230_SERVO,angle);
}

void Gimbal_Forward(void)
{
    Gimbal_SetAngle(-30);
}
