#ifndef SERVO_H
#define SERVO_H

#include "tim.h"

#define SERVO_RESET_PULSE  1500U  // 舵机复位脉宽，单位：μs

typedef enum {
    K230_SERVO = TIM_CHANNEL_1,
    LEFT_SERVO = TIM_CHANNEL_2,
    RIGHT_SERVO = TIM_CHANNEL_3
}Serve_ID;

static uint16_t DegToPulse(int8_t angle)
{
    return SERVO_RESET_PULSE + 10*angle;
}

void Servo_Init(void);

void Servo_SetPulse(Serve_ID serve,uint16_t pulse);

void Servo_SetAngle(Serve_ID serve,int8_t angle);

void Servo_Reset(Serve_ID serve);

#endif
