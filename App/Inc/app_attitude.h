#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include "main.h"

float Attitude_GetPitch(void);
float Attitude_GetYaw(void);

void Attitude_Update(float dt);

#endif
