#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include "utils.h"
#include "FreeRTOS.h"

typedef struct
{
    float ds1;
    float ds2;
    float ds3;
} WheelDistance_t;

// 小车自转半径，单位 mm
#define CHASSIS_RADIUS_MM 120.4f

// 万向平移
void Chassis_Move(int16_t vx, int16_t vy);

// 全向运动，支持平移和自转同时进行
void Chassis_SetVelocity(float vx, float vy, float omega);

// 返回当前轮子累计路程
BaseType_t Chassis_GetWheelDistance(WheelDistance_t *distance);

// 基础运动
void Chassis_Forward(uint16_t speed);
void Chassis_Backward(uint16_t speed);
void Chassis_MoveLeft(uint16_t speed);
void Chassis_MoveRight(uint16_t speed);
void Chassis_Stop(void);

// 原地自转，单位 °/s，逆时针为正
void Chassis_Rotate(float omega);

#endif
