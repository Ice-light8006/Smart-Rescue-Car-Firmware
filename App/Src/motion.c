#include "motion.h"
#include "chassis.h"
#include <math.h>

static Odometry_t goal;
static uint8_t motion_enable = 0;

// 角度归一化函数
static float NormalizeYaw(float yaw)
{
    while (yaw >= 180.0f)
        yaw -= 360.0f;

    while (yaw < -180.0f)
        yaw += 360.0f;

    return yaw;
}

// 全局速度转换为车体速度
// yaw: 当前全局航向角，单位为°
static void Motion_ToLocal(float Vx, float Vy, float yaw,
                           float *vx, float *vy)
{
    float rad = yaw * DEG_TO_RAD;
    float c = cosf(rad);
    float s = sinf(rad);

    *vx =  Vx * c + Vy * s;
    *vy = -Vx * s + Vy * c;
}

void Motion_Enable(void)
{
    motion_enable = 1;
}

void Motion_Disable(void)
{
    motion_enable = 0;
    Chassis_Stop();
}

void Motion_SetYaw(float yaw)
{
    yaw = NormalizeYaw(yaw);
    goal.yaw = yaw;
}

void Motion_SetX(float x)
{
    if (x > 3000 || x < 0)
    {
        return;
    }
    goal.x = x;
}

void Motion_SetY(float y)
{
    if (y > 3000 || y < 0)
    {
        return;
    }
    goal.y = y;
}

void Motion_SetGoal(Odometry_t g)
{
    goal = g;
}

void Motion_Update(void)
{
    if(motion_enable == 0)
    {
        return;
    }
    Odometry_t pos = Location_Get();

    float error_yaw = goal.yaw - pos.yaw;

    // 角度变化量归一化
    error_yaw = NormalizeYaw(error_yaw);

    float error_x = goal.x - pos.x;
    float error_y = goal.y - pos.y;

    // 全局速度与角速度
    float omega = YAW_KP * error_yaw;
    float vx = VX_KP * error_x;
    float vy = VY_KP * error_y;

    // 全局速度转换成小车的速度
    float Vx,Vy;
    Motion_ToLocal(vx,vy,pos.yaw,&Vx,&Vy);

    Chassis_SetVelocity(Vx, Vy, omega);
}
