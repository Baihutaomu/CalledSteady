#ifndef APP_GIMBAL_H
#define APP_GIMBAL_H

#include "main.h"

void Gimbal_Init(void);
void Gimbal_SetPitch(float pitch, float dt);
void Gimbal_SetYaw(float yaw, float dt);
float Gimbal_GetTargetPitch(void);
float Gimbal_GetTargetYaw(void);

void Gimbal_Tick(void);

#endif
