#ifndef APP_AIM_H
#define APP_AIM_H

#include "main.h"
#include "algo_vector.h"

void Aim_SetTarget(Vector target, uint8_t updateModel);
void Aim_SetMode(uint8_t mode);
float Aim_GetLaserX(void);
float Aim_GetLaserY(void);

float *Aim_GetLaserXPtr(void);
float *Aim_GetLaserY80Ptr(void);
float *Aim_GetLaserY140Ptr(void);

void Aim_Tick(void);

#endif
