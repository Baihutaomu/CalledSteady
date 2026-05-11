#ifndef BSP_CAMERA_PORT_H
#define BSP_CAMERA_PORT_H

#include "main.h"

void Camera_Port_Init(void);
void Camera_Port_Transmit(uint8_t *data, uint32_t length);
void Camera_Port_ReceiveCallback(uint32_t length);

#endif
