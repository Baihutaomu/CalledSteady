#ifndef BSP_MPU6050_PORT_H
#define BSP_MPU6050_PORT_H

#include "main.h"

void MPU6050_Port_Init(void);
void MPU6050_Port_Write(uint8_t addr, uint8_t *data, uint32_t length);
void MPU6050_Port_Read(uint8_t addr, uint8_t *data, uint32_t length);

#endif
