#include "gripper.h"
#include "servo.h"

void Gripper_CloseLeft(void)
{
    Servo_SetAngle(LEFT_SERVO,(int8_t)-36);
}

void Gripper_OpenLeft(void)
{
    Servo_SetAngle(LEFT_SERVO,0);
}

void Gripper_CloseRight(void)
{
    Servo_SetAngle(RIGHT_SERVO,(int8_t)-36);
}

void Gripper_OpenRight(void)
{
    Servo_SetAngle(RIGHT_SERVO,0);
}

void Gripper_ResetLeft(void)
{
    Servo_Reset(LEFT_SERVO);
}

void Gripper_ResetRight(void)
{
    Servo_Reset(RIGHT_SERVO);
}

void Gripper_Reset(void)
{
    Gripper_ResetLeft();
    Gripper_ResetRight();
}

void Gripper_Open(void)
{
    Gripper_OpenLeft();
    Gripper_OpenRight();
}

void Gripper_Close(void)
{
    Gripper_CloseLeft();
    Gripper_CloseRight();
}
