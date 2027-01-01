#ifndef HWT101_H
#define HWT101_H

#include "i2c.h"

/* ================= 设备地址 ================= */

#define HWT101_I2C_ADDR          (0x50U << 1)  // IIC设备地址，适用于HAL库

/* ================= 数据寄存器 ================= */

#define HWT101_REG_GYRO_Z_RAW    0x38U  // Z轴原始角速度
#define HWT101_REG_GYRO_Z        0x39U  // Z轴校准后角速度
#define HWT101_REG_YAW           0x3FU  // Z轴航向角

/* ================= 配置寄存器 ================= */

#define HWT101_REG_SAVE          0x00U  // 保存配置
#define HWT101_REG_CALSW         0x01U  // 手动获取零偏
#define HWT101_REG_RRATE         0x03U  // 输出速率
#define HWT101_REG_BAUD          0x04U  // 串口波特率
#define HWT101_REG_IIC_ADDR      0x1AU  // IIC设备地址配置
#define HWT101_REG_LEDOFF        0x1BU  // LED控制
#define HWT101_REG_VERSION       0x2EU  // 版本号起始地址
#define HWT101_REG_KEY           0x69U  // 解锁寄存器
#define HWT101_REG_YAW_RESET     0x76U  // Z轴角度归零

/* ================= 校准寄存器 ================= */

#define HWT101_REG_WORKMODE      0x48U  // Z轴工作模式
#define HWT101_REG_GYRO_PTP      0x4AU  // 静止峰峰值
#define HWT101_REG_PTP_TIME      0x4BU  // 峰峰值获取时间
#define HWT101_REG_GYRO_BIAS     0x4CU  // Z轴零偏值
#define HWT101_REG_BIAS_TIME     0x4DU  // 零偏获取时间
#define HWT101_REG_STATIC_THRE   0x4EU  // Z轴静止阈值
#define HWT101_REG_STATIC_TIME   0x4FU  // Z轴稳定时间
#define HWT101_REG_GYRO_CAL_THR  0x61U  // 陀螺仪静止阈值
#define HWT101_REG_GYRO_CAL_TIME 0x63U  // 自动校准时间
#define HWT101_REG_WERROR        0x6AU  // 陀螺仪变化值
#define HWT101_REG_WZ_TIME       0x6EU  // 角速度连续静止时间
#define HWT101_REG_WZ_STATIC     0x6FU  // 角速度积分阈值

/* ================= 控制指令值 ================= */

#define HWT101_KEY_UNLOCK        0xB588U // 解锁
#define HWT101_SAVE_CONFIG       0x0000U // 保存配置
#define HWT101_YAW_RESET         0x0000U // 航向角归零

#define HWT101_MODE_NORMAL       0x0000U // 正常模式
#define HWT101_MODE_PTP          0x0001U // 求峰峰值模式
#define HWT101_MODE_BIAS         0x0002U // 求零偏模式

/* ================= 输出频率 ================= */

#define HWT101_RATE_10HZ         0x0006U
#define HWT101_RATE_20HZ         0x0007U
#define HWT101_RATE_50HZ         0x0008U
#define HWT101_RATE_100HZ        0x0009U
#define HWT101_RATE_200HZ        0x000BU
#define HWT101_RATE_500HZ        0x000CU

/* ================= 数据换算系数 ================= */

#define HWT101_YAW_SCALE         (180.0f / 32768.0f)
#define HWT101_GYRO_SCALE        (2000.0f / 32768.0f)

HAL_StatusTypeDef HWT101_Init(void);

HAL_StatusTypeDef HWT101_ReadYaw(float *yaw);

HAL_StatusTypeDef HWT101_ReadGyroZ(float *gyro_z);

HAL_StatusTypeDef HWT101_ResetYaw(void);

#endif
