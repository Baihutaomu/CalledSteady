#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include "main.h"

void Attitude_Init(void);
float Attitude_GetPitch(void);
float Attitude_GetYaw(void);

void Attitude_Update(float dt);

#endif
