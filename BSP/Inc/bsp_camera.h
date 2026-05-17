#ifndef BSP_CAMERA_H
#define BSP_CAMERA_H

#include "main.h"

void Camera_Init(void);
void Camera_GetError(int16_t *x, int16_t *y);
uint16_t Camera_GetFrameHead(void);
uint32_t Camera_GetFrameLength(void);
uint32_t Camera_GetFrameCount(void);

void Camera_SetLaserPosition(int16_t x, int16_t y);

void Camera_ReceiveCallback(uint8_t *data, uint32_t length);

#endif
