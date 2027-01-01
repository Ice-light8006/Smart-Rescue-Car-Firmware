#include "App_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "location.h"
#include "usart.h"

void Task_Init(void)
{
    vTaskCreate(Location_Update_Task, "LocationUpdate", TASK_STACK_SIZE, NULL, 24, NULL);
    vTaskCreate(Output_Task,"OutputTask",TASK_STACK_SIZE,NULL,24,NULL);
}

void Location_Update_Task(void)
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
