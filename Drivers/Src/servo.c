#include "servo.h"

void Servo_Init(void)
{
    HAL_TIM_PWM_Start(&htim1,K230_SERVO);
    HAL_TIM_PWM_Start(&htim1,LEFT_SERVO);
    HAL_TIM_PWM_Start(&htim1,RIGHT_SERVO);
}

void Servo_SetPulse(Serve_ID serve,uint16_t pulse)
{
    __HAL_TIM_SET_COMPARE(&htim1,serve,pulse);
}

void Servo_SetAngle(Serve_ID serve,int8_t angle)
{
    __HAL_TIM_SET_COMPARE(&htim1,serve,DegToPulse(angle));
}

void Servo_Reset(Serve_ID serve)
{
    __HAL_TIM_SET_COMPARE(&htim1,serve,SERVO_RESET_PULSE);
}
