#ifndef APP_TASK_H
#define APP_TASK_H

void Task_Init(void);

void Location_Task(void *argument);

void Output_Task(void *argument);

void Motion_Task(void* argument);

void Gimbal_Task(void* argument);

void Track_Task(void *argument);

void K230_Task(void *argument);

#endif
