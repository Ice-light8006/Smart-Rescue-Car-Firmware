#include "location.h"
#include "App_Usart.h"
#include "HWT101.h"
#include "chassis.h"
#include <math.h>

static Odometry_t pos;
static float pre_yaw;

void Location_Init(uint8_t x)
{
    switch (x)
    {
    case 1:
    {
        pos.x = 150;
        pos.y = 2902.62f;
        pos.yaw = 180;
        break;
    }
    case 2:
    {
        pos.x = 2850;
        pos.y = 2902.62f;
        pos.yaw = 180;
        break;
    }
    case 3:
    {
        pos.x = 150;
        pos.y = 97.38f;
        pos.yaw = 0;
        break;
    }
    case 4:
    {
        pos.x = 2850.0f;
        pos.y = 97.38f;
        pos.yaw = 0;
        break;
    }
    default:
    {
        break;
    }
    }
    pre_yaw = 0;
}

void Location_Update(void)
{
    float yaw;
    if (HWT101_ReadYaw(&yaw) != HAL_OK)
        return;
    if (yaw >= 180)
    {
        yaw -= 360;
    }
    float delta_yaw = yaw - pre_yaw;
    if (delta_yaw >= 180)
    {
        delta_yaw -= 360;
    }
    else if (delta_yaw <= -180)
    {
        delta_yaw += 360;
    }
    WheelDistance_t distance;
    Chassis_GetWheelDistance(&distance);
    float dx = (-distance.ds1 - distance.ds2 - 2 * distance.ds3) / 3;
    float dy = (distance.ds1 - distance.ds2) / 1.7320508f;
    float yaw_avg = delta_yaw / 2 + pos.yaw;
    float dX = dx * cos(yaw_avg * DEG_TO_RAD) - dy * sin(yaw_avg * DEG_TO_RAD);
    float dY = dx * sin(yaw_avg * DEG_TO_RAD) + dy * cos(yaw_avg * DEG_TO_RAD);
    pos.x += dX;
    pos.y += dY;
    pos.yaw += delta_yaw;
    pre_yaw = yaw;
}

Odometry_t Location_Get(void)
{
    return pos;
}
