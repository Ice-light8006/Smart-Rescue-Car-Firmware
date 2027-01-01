#include "App_Usart.h"

#include <stdlib.h>
#include <string.h>
#include "gimbal.h"

static UsartRx_t MotorRx;
static UsartRx_t K230Rx;
static UsartRx_t DebugRx;

static MotorPulses_t motorPulses;
static BaseType_t motorPulsesValid = pdFALSE;

// 读取一个以逗号结束的有符号十进制数，成功后移到下一字段
static BaseType_t ParsePulse(const char **cursor, int32_t *pulse)
{
    const char *p = *cursor;
    int negative = (*p == '-');
    int64_t value = 0;

    if (negative || *p == '+')
        p++;
    if (*p < '0' || *p > '9')
        return pdFALSE;

    while (*p >= '0' && *p <= '9')
    {
        value = value * 10 + (*p - '0');
        if (value > (int64_t)INT32_MAX + negative)
            return pdFALSE;
        p++;
    }
    if (*p != ',')
        return pdFALSE;

    *pulse = (int32_t)(negative ? -value : value);
    *cursor = p + 1;
    return pdTRUE;
}

// $MAll:M1,M2,M3,M4#，仅在整帧有效时更新三路累计脉冲
static void ParseMAll(const char *frame)
{
    MotorPulses_t next;
    if (strncmp(frame, "$MAll:", 6) != 0 && strncmp(frame, "$MALL:", 6) != 0)
        return;

    const char *p = frame + 6;
    if (!ParsePulse(&p, &next.m1) || !ParsePulse(&p, &next.m2) ||
        !ParsePulse(&p, &next.m3))
        return;

    // 跳过 M4，只检查字段和帧尾，不转换或保存它的数值
    if (*p == '-' || *p == '+')
        p++;
    if (*p < '0' || *p > '9')
        return;
    while (*p >= '0' && *p <= '9')
        p++;
    if (*p != '#')
        return;

    taskENTER_CRITICAL();
    motorPulses = next;
    motorPulsesValid = pdTRUE;
    taskEXIT_CRITICAL();
}

BaseType_t Usart_GetMAll(MotorPulses_t *pulses)
{
    BaseType_t valid;
    if (pulses == NULL)
        return pdFALSE;

    taskENTER_CRITICAL();
    valid = motorPulsesValid;
    if (valid)
        *pulses = motorPulses;
    taskEXIT_CRITICAL();
    return valid;
}

void Usart_Init(void)
{
    MotorRx.UsartQueue = xQueueCreate(128, sizeof(uint8_t));
    K230Rx.UsartQueue = xQueueCreate(128, sizeof(uint8_t));
    DebugRx.UsartQueue = xQueueCreate(128,sizeof(uint8_t));
    MotorRx.index = 0;
    K230Rx.index = 0;
    DebugRx.index = 0;
    MotorRx.huart = &huart2;
    K230Rx.huart = &huart6;
    DebugRx.huart = &huart1;
    xTaskCreate(Usart_Task, "MotorUsartTask", TASK_STACK_SIZE, &MotorRx, 32, NULL);
    xTaskCreate(Usart_Task, "MotorUsartTask", TASK_STACK_SIZE, &K230Rx, 32, NULL);
    xTaskCreate(Usart_Task, "MotorUsartTask", TASK_STACK_SIZE, &DebugRx, 32, NULL);
}

void Usart_Task(void *argument)
{
    UsartRx_t *rx = (UsartRx_t*)argument;
    uint8_t data;
    HAL_UART_Receive_IT(rx->huart, &rx->rxdata, 1);

    while (1)
    {
        if (xQueueReceive(rx->UsartQueue, &data, portMAX_DELAY) == pdPASS)
        {
            // 收到帧头，开始接收新的一帧
            if (data == '$')
            {
                rx->index = 0;
            }
            else if (rx->index == 0)
            {
                continue;
            }

            // 防止数组越界
            if (rx->index >= BUFFER_SIZE - 1)
            {
                rx->index = 0;
                continue;
            }

            // 将数据存入数组
            rx->buffer[rx->index++] = data;

            // 收到帧尾
            if (data == '#')
            {
                rx->buffer[rx->index] = '\0';

                if(rx == &MotorRx)
                {
                    ParseMAll((const char *)rx->buffer);
                }
                else if(rx == &K230Rx)
                {

                }
                else if(rx == &DebugRx)
                {
                    // 仅在本分支声明 chassis.h 中的底盘接口
                    extern void Chassis_Move(int16_t vx, int16_t vy);
                    extern void Chassis_Stop(void);

                    const int16_t speed = 300;  // mm/s
                    const int16_t diagonal = (int16_t)(speed * 0.70710678f + 0.5f);
                    int16_t vx = 0, vy = 0;

                    if (rx->index == 3)  // $W#、$S#、$A#、$D#
                    {
                        switch (rx->buffer[1])
                        {
                            case 'W': vy =  speed; break;
                            case 'S': vy = -speed; break;
                            case 'A': vx = -speed; break;
                            case 'D': vx =  speed; break;
                            default: break;
                        }
                    }
                    else if (rx->index == 4 &&
                             (rx->buffer[1] == 'W' || rx->buffer[1] == 'S') &&
                             (rx->buffer[2] == 'A' || rx->buffer[2] == 'D'))
                    {
                        // 上位机先发纵向键，再发横向键，斜向保持相同合速度
                        vy = (rx->buffer[1] == 'W') ? diagonal : -diagonal;
                        vx = (rx->buffer[2] == 'D') ? diagonal : -diagonal;
                    }

                    if (vx != 0 || vy != 0)
                    {
                        Chassis_Move(vx, vy);
                        vTaskDelay(pdMS_TO_TICKS(50));
                        Chassis_Stop();
                    }
                }

                rx->index = 0;
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    UsartRx_t *rx;
    if (huart == &huart2)
    {
        rx = &MotorRx;
    }
    else if (huart == &huart6)
    {
        rx = &K230Rx;
    }
    else if (huart == &huart1)
    {
        rx = &DebugRx;
    }
    else
    {
        return;
    }

    // 将收到的一个字节放入队列
    xQueueSendFromISR(rx->UsartQueue, &rx->rxdata, &xHigherPriorityTaskWoken);

    // 开启下一次接收
    HAL_UART_Receive_IT(rx->huart, &rx->rxdata, 1);

    // 如果唤醒了更高优先级的任务，则请求任务切换
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
