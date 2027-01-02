#ifndef APP_USART_H
#define APP_USART_H
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "protocol.h"

#define BUFFER_SIZE 1024

typedef struct
{
    UART_HandleTypeDef *huart;   // 串口句柄
    uint8_t rxdata;              // 中断接收字节
    uint8_t buffer[BUFFER_SIZE]; // 帧缓冲区
    uint16_t index;              // 当前接收位置
    QueueHandle_t UsartQueue;    // 接收队列
} UsartRx_t;

// 驱动板上报的原始累计脉冲，保留转向符号
typedef struct
{
    int32_t m1;
    int32_t m2;
    int32_t m3;
} MotorPulses_t;

// 任务中读取最近一帧，尚未收到有效帧或传入空指针时返回 pdFALSE
BaseType_t Usart_GetMAll(MotorPulses_t *pulses);

Cube_Pos Usart_GetCube(void);

void Usart_Init(void);

void Usart_Task(void *argument);

#endif
