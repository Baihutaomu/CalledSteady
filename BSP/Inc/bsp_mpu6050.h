#ifndef BSP_MPU6050_H
#define BSP_MPU6050_H

#include "main.h"

void MPU6050_Init(void);
void MPU6050_GetAccel(float *x, float *y, float *z);
void MPU6050_GetAccelRaw(float *x, float *y, float *z);
void MPU6050_GetGyro(float *x, float *y, float *z);
void MPU6050_GetGyroRaw(float *x, float *y, float *z);

void MPU6050_Update(void);

#endif
