#ifndef APP_GIMBAL_H
#define APP_GIMBAL_H

#include "main.h"

void Gimbal_Init(void);
void Gimbal_SetPitch(float pitch);
void Gimbal_SetYaw(float yaw);
float Gimbal_GetPitch(void);
float Gimbal_GetYaw(void);

void Gimbal_Tick(void);

#endif
