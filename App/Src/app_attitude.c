#include "app_attitude.h"

#include "bsp_mpu6050.h"

float attitude_pitch;
float attitude_yaw;

void Attitude_Init(void)
{
  MPU6050_Init();
}

float Attitude_GetPitch(void)
{
  return attitude_pitch;
}

float Attitude_GetYaw(void)
{
  return attitude_yaw;
}

void Attitude_Update(void)
{
  MPU6050_Update();


}
