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
#include "cube_goal.h"
#include "chassis.h"

int receive = 0;


void Task_Init(void)
{
    xTaskCreate(Location_Task, "LocationTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(Output_Task, "OutputTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(Motion_Task, "MotionTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(Gimbal_Task, "GimbalTask", TASK_STACK_SIZE, NULL, 24, NULL);
    xTaskCreate(Track_Task,"TrackTask",TASK_STACK_SIZE,NULL,24,NULL);
    xTaskCreate(K230_Task,"K230Task",TASK_STACK_SIZE,NULL,24,NULL);
}

void Location_Task(void *argument)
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

void Motion_Task(void *argument)
{
    while (1)
    {
        Motion_Update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Gimbal_Task(void *argument)
{
    while (1)
    {
        Gimbal_Track(Usart_GetCube().y);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void Track_Task(void *argument)
{
    Cube_Pos cube;
    Odometry_t goal;
    while (1)
    {
        cube = Usart_GetCube();
        printf("CubeX:%d,CubeY:%d",cube.x,cube.y);
        if(cube.x<0 || cube.y<0)
        {
            Motion_Disable();  // 关闭之前的运动控制
            Gimbal_Forward();
            Chassis_Rotate(90);
            vTaskDelay(pdMS_TO_TICKS(500));
            Chassis_Stop();
        }
        if (Cube_GetGoal(cube, &goal) == pdTRUE)
        {
            Motion_SetGoal(goal);
            Motion_Enable();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void K230_Task(void* argument)
{
    while(1)
    {
        if(!receive)
        {
            HAL_UART_Transmit(&huart6,"#A,0",4,HAL_MAX_DELAY);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
