#include "App_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "location.h"
#include "usart.h"
#include "motion.h"
#include <stdio.h>
#include "gimbal.h"
#include "protocol.h"
#include "App_Usart.h"

void Task_Init(void)
{
    xTaskCreate(Location_Task, "LocationTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(Output_Task,"OutputTask",TASK_STACK_SIZE,NULL,24,NULL);
    xTaskCreate(Motion_Task,"MotionTask",TASK_STACK_SIZE,NULL,24,NULL);
    xTaskCreate(Gimbal_Task,"GimbalTask",TASK_STACK_SIZE,NULL,24,NULL);
}                      

void Location_Task(void* argument)
{
    while (1)
    {
        Location_Update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Output_Task(void *argument)
{
    while (1)
    {
        Odometry_t pos = Location_Get();
        printf("x = %f,y = %f,yaw = %f\n", pos.x, pos.y, pos.yaw);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void Motion_Task(void* argument)
{
    while(1)
    {
        Motion_Update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Gimbal_Task(void* argument)
{
    while(1)
    {
        Gimbal_Track(Usart_GetCube().y);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
