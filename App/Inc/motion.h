#ifndef MOTION_H
#define MOTION_H

#include "location.h"

#define YAW_KP 2.0f
#define VX_KP 2.0f
#define VY_KP 2.0f

void Motion_Enable(void);

void Motion_Disable(void);

void Motion_SetYaw(float yaw);

void Motion_SetX(float x);

void Motion_SetY(float y);

void Motion_SetGoal(Odometry_t g);

void Motion_Update(void);

#endif
