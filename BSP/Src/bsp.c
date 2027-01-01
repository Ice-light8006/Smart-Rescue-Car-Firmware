#include "bsp.h"
#include "App_Task.h"

void bsp_init(void)
{
    Usart_Init();
    Motor_Init();
    Servo_Init();
    
    HWT101_Init();
    Location_Init(3);
    Task_Init();
}
