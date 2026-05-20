#ifndef BSP_CAMERA_H
#define BSP_CAMERA_H

#include "main.h"
#include "algo_vector.h"

void Camera_Init(void);
uint8_t Camera_Ready(void);
void Camera_GetTarPos(int16_t *x, int16_t *y);
void Camera_GetAttitude(float *pitch, float *yaw);
Vector Camera_GetPosition(void);
uint32_t Camera_GetTime(void);
uint16_t Camera_GetFrameHead(void);
uint32_t Camera_GetFrameLength(void);
uint32_t Camera_GetFrameCount(void);

void Camera_ReceiveCallback(uint8_t *data, uint32_t length);

#endif
