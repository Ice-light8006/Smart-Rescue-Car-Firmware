#include "bsp.h"
#include "FreeRTOS.h"
#include "task.h"
#include "time.h"
#include "motor.h"
#include "chassis.h"
#include "servo.h"
#include "gripper.h"
#include "gimbal.h"
#include "App_Usart.h"
#include "HWT101.h"
#include <string.h>
#include "location.h"

void bsp_task(void *argument)
{
    while (1)
    {
        float yaw;
        Odometry_t pos = Location_Get();
        ;
        float GyroZ;
        HWT101_ReadYaw(&yaw);
        HWT101_ReadGyroZ(&GyroZ);
        char str[100];
        snprintf(str, 100, "x = %f,y = %f,yaw = %f\n", pos.x, pos.y,pos.yaw);
        HAL_UART_Transmit(&huart1, (uint8_t *)str, strlen(str), HAL_MAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void bsp_init(void)
{
    Usart_Init();
    Motor_Init();
    Servo_Init();
    
    HWT101_Init();
    Location_Init(3);
    xTaskCreate(bsp_task, "DebugTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(bsp_update, "Update", TASK_STACK_SIZE, NULL, 24, NULL);
}

void bsp_update(void *argument)
{
    while (1)
    {
        Location_Update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
