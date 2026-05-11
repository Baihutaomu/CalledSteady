#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include "main.h"

void Attitude_Init(void);
float Attitude_GetPitch(void);
float Attitude_GetPitchSpeed(void);
float Attitude_GetYaw(void);
float Attitude_GetYawSpeed(void);
float Attitude_GetCarYaw(void);

void Attitude_Update(float dt);

void Attitude_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length);

#endif
