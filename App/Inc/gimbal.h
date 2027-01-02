#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>

#define GIMBAL_ANGLE_LOOK_UP (-35)      // 抬头观察，单位为度
#define GIMBAL_ANGLE_GRIPPER_CHECK (17) // 检测物体是否进入夹爪内部，单位为度
#define GIMBAL_ANGLE_LEVEL (-46)    // 云台水平角度
#define GIMBAL_KP 0.1f
#define IMAGE_HEIGHT 480
#define IMAGE_WIDTH 800

void Gimbal_EnableTrack(void);

void Gimbal_CloseTrack(void);

void Gimbal_Reset(void);

void Gimbal_SetAngle(int8_t angle);

void Gimbal_Forward(void);

void Gimbal_Track(float track_y);

#endif
