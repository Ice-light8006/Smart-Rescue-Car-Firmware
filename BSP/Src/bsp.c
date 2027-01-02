#include "bsp.h"
#include "App_Task.h"
#include "App_Usart.h"
#include "motor.h"
#include "servo.h"
#include "HWT101.h"
#include "location.h"

void bsp_init(void)
{
    Usart_Init();
    Motor_Init();
    Servo_Init();
    HWT101_Init();
    Location_Init(3);
    Task_Init();
}
