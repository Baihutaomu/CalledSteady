#ifndef APP_GIMBAL_H
#define APP_GIMBAL_H

#include "main.h"

void Gimbal_Init(void);
void Gimbal_SetPitch(float Pitch);
void Gimbal_SetYaw(float yaw);

void Gimbal_Tick(void);

#endif
