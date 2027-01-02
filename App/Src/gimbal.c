#include "gimbal.h"
#include "servo.h"

static float gimbal_goal;
static uint8_t gimbal_enable = 0;

void Gimbal_EnableTrack(void)
{
    gimbal_enable = 1;
}

void Gimbal_CloseTrack(void)
{
    gimbal_enable = 0;
}

void Gimbal_Reset(void)
{
    Servo_Reset(K230_SERVO);
}

void Gimbal_SetAngle(int8_t angle)
{
    Servo_SetAngle(K230_SERVO, angle);
}

void Gimbal_Forward(void)
{
    gimbal_goal = GIMBAL_ANGLE_LOOK_UP;
    Gimbal_SetAngle(GIMBAL_ANGLE_LOOK_UP);
}

void Gimbal_SetGoal(float deg)
{
    gimbal_goal = deg;
}

void Gimbal_Track(float track_y)
{
    if (!gimbal_enable)
    {
        return;
    }
    if (track_y > IMAGE_HEIGHT || track_y < 0)
    {
        return;
    }

    float error = track_y - IMAGE_HEIGHT / 2;

    gimbal_goal += GIMBAL_KP * error;

    Gimbal_SetAngle(gimbal_goal);
}
