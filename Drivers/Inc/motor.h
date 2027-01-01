#ifndef MOTOR_H
#define MOTOR_H
#include "usart.h"
#include "utils.h"

#define MOTOR1_DIR 1
#define MOTOR2_DIR 1
#define MOTOR3_DIR -1

// 轮子半径
#define WHEEL_DIAMETER 60

#define MOTOR_PWM_MAX 3600
#define MOTOR_PWM_MIN -3600

#define MOTOR_SPD_MAX 1000
#define MOTOR_SPD_MIN -1000

// 编码器线数
#define ENCODER_LINES 500.0f

// 电机减速比
#define REDUCTION_RATIO 30.0f

// 编码器倍频系数
#define FREQUENCY_FACTOR 4.0f

// 电机停止
#define MOTOR_STOP_CMD "$pwm:0,0,0,0#"
#define MOTOR_STOP_LEN (sizeof(MOTOR_STOP_CMD) - 1U)

// 关闭数据上报
#define MOTOR_UPLOAD_OFF_CMD "$upload:0,0,0#"
#define MOTOR_UPLOAD_OFF_LEN (sizeof(MOTOR_UPLOAD_OFF_CMD) - 1U)

// 仅开启四路编码器累计脉冲上报
#define MOTOR_UPLOAD_MALL_CMD "$upload:1,0,0#"
#define MOTOR_UPLOAD_MALL_LEN (sizeof(MOTOR_UPLOAD_MALL_CMD) - 1U)

// 读取 Flash 配置
#define MOTOR_READ_FLASH_CMD "$read_flash#"
#define MOTOR_READ_FLASH_LEN (sizeof(MOTOR_READ_FLASH_CMD) - 1U)



// 设置编码器线数
HAL_StatusTypeDef Motor_SetEncoderLines(uint16_t lines);

// 设置减速比
HAL_StatusTypeDef Motor_SetReductionRatio(uint16_t ratio);

// 设置死区补偿
HAL_StatusTypeDef Motor_SetDeadZone(uint16_t deadzone);

// 设置轮径，单位 mm
HAL_StatusTypeDef Motor_SetWheelDiameter(float diameter);

// 设置电机 PID 参数
HAL_StatusTypeDef Motor_SetPID(float kp, float ki, float kd);

// 设置电机PWM
HAL_StatusTypeDef Motor_SetPWM(int m1, int m2, int m3);

// 设置电机转速
HAL_StatusTypeDef Motor_SetSpeed(int m1, int m2, int m3);

// 发送一次后，驱动板持续上报 $MAll:M1,M2,M3,M4#
HAL_StatusTypeDef Motor_EnableMAllUpload(void);

HAL_StatusTypeDef Motor_CloseUpload(void);

void Motor_Init(void);

#endif
