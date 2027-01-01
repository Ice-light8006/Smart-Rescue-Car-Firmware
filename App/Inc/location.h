#ifndef LOCATION_H
#define LOCATION_H

#include "main.h"
#include "FreeRTOS.h"

typedef struct
{
    float x;       // 全局X坐标，mm
    float y;       // 全局Y坐标，mm
    float yaw;     // 航向角，°
} Odometry_t;

void Location_Init(uint8_t x);

BaseType_t Location_Update(void);

Odometry_t Location_Get(void);

#endif
