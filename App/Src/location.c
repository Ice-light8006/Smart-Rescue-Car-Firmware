#include "location.h"
#include "HWT101.h"
#include "chassis.h"
#include <math.h>

// 车中心的全局坐标
static Odometry_t pos;

// 上一次的航向角
static float pre_yaw;

// 上一次读取到的总路程
static WheelDistance_t pre_distance;

// 是否是第一次读取数据的标志位
static uint8_t initialized;

void Location_Init(uint8_t x)
{
    initialized = 0;
    pre_yaw = 0;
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
}

BaseType_t Location_Update(void)
{
    float yaw;
    if (HWT101_ReadYaw(&yaw) != HAL_OK)
        return pdFALSE;
    if (yaw >= 180)
    {
        yaw -= 360;
    }
    float delta_yaw = yaw - pre_yaw;
    if (delta_yaw >= 180)
    {
        delta_yaw -= 360;
    }
    else if (delta_yaw < -180)
    {
        delta_yaw += 360;
    }
    WheelDistance_t distance;
    if (Chassis_GetWheelDistance(&distance) != pdTRUE)
    {
        return pdFALSE;
    }
    if (!initialized)
    {
        pre_distance = distance;
        initialized = 1;
        return pdFALSE;
    }
    WheelDistance_t delta_distance;
    delta_distance.ds1 = distance.ds1 - pre_distance.ds1;
    delta_distance.ds2 = distance.ds2 - pre_distance.ds2;
    delta_distance.ds3 = distance.ds3 - pre_distance.ds3;

    // 计算相对于车的坐标系的位移
    float dx = (-delta_distance.ds1 - delta_distance.ds2 - 2 * delta_distance.ds3) / 3;
    float dy = (delta_distance.ds1 - delta_distance.ds2) / 1.7320508f;

    // 计算偏向角的平均值
    float yaw_avg = delta_yaw / 2 + pos.yaw;

    // 计算相对于全局坐标系的位移
    float dX = dx * cos(yaw_avg * DEG_TO_RAD) - dy * sin(yaw_avg * DEG_TO_RAD);
    float dY = dx * sin(yaw_avg * DEG_TO_RAD) + dy * cos(yaw_avg * DEG_TO_RAD);

    // 更新全局坐标
    pos.x += dX;
    pos.y += dY;

    // 更新全局航向角
    pos.yaw += delta_yaw;

    // 更新记录的上次航向角
    pre_yaw = yaw;

    // 更新记录的上次轮子累计路程
    pre_distance = distance;

    return pdTRUE;
}

Odometry_t Location_Get(void)
{
    return pos;
}
