#include "app_attitude.h"

#include "bsp_mpu6050.h"
#include <math.h>
#include "algo_filter.h"

#define DtoR 0.01745329f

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

void Attitude_Update(float dt)
{
  static const float alpha = 0.001f;

  // 更新MPU6050数据
  MPU6050_Update();
  // 获取MPU6050原始数据
  float accel_x, accel_y, accel_z;
  float gyro_x, gyro_y, gyro_z;
  MPU6050_GetAccel(&accel_x, &accel_y, &accel_z);
  MPU6050_GetGyro(&gyro_x, &gyro_y, &gyro_z);

  // 计算俯仰角
  // 分别计算加速度计和陀螺仪解算出的俯仰角
  float accel_pitch = atan2f(-accel_x, accel_z) / DtoR;
  float gyro_pitch = attitude_pitch + gyro_y * dt;
  // 互补滤波融合数据
  attitude_pitch = Filter_Complementary(accel_pitch, gyro_pitch, alpha);

  // 计算偏航角
  float gyro_yaw = attitude_yaw + gyro_z * dt / cosf(attitude_pitch * DtoR);
  attitude_yaw = gyro_yaw;
}
