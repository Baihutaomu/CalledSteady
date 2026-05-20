#include "app_attitude.h"

#include "bsp_mpu6050.h"
#include <math.h>
#include "algo_filter.h"
#include "bsp_qd4310.h"

#define DtoR 0.01745329f

float attitude_pitch;
float attitude_pitchSpeed;
float attitude_yaw;
float attitude_yawSpeed;

float attitude_PreCarYaw;

void Attitude_Init(void)
{
  // 用云台底座电机角度初始化偏航角
  attitude_yaw = QD4310_GetAngle();

  // 用加速度计角度初始化俯仰角
  float accel_x, accel_y, accel_z;
  MPU6050_GetAccel(&accel_x, &accel_y, &accel_z);
  attitude_pitch = atan2f(-accel_x, accel_z) / DtoR;
}

float Attitude_GetPitch(void)
{
  return attitude_pitch;
}

float Attitude_GetPitchSpeed(void)
{
  return attitude_pitchSpeed;
}

float Attitude_GetYaw(void)
{
  return attitude_yaw;
}

float Attitude_GetYawSpeed(void)
{
  return attitude_yawSpeed;
}

float Attitude_GetCarYaw(void)
{
  return attitude_PreCarYaw;
}

void Attitude_Update(float dt)
{
  static const float alpha = 0.001f;

  // 获取MPU6050原始数据
  float accel_x, accel_y, accel_z;
  float gyro_x, gyro_y, gyro_z;
  MPU6050_GetAccel(&accel_x, &accel_y, &accel_z);
  MPU6050_GetGyro(&gyro_x, &gyro_y, &gyro_z);

  // 计算俯仰角
  // 分别计算加速度计和陀螺仪解算出的俯仰角
  float accel_pitch = atan2f(-accel_x, accel_z) / DtoR;
  attitude_pitchSpeed = gyro_y;
  float gyro_pitch = attitude_pitch + attitude_pitchSpeed * dt;
  // 互补滤波融合数据
  attitude_pitch = Filter_Complementary(accel_pitch, gyro_pitch, alpha);

  // 计算偏航角
  // 计算加速度计解算出的偏航角
  attitude_yawSpeed = gyro_z / cosf(attitude_pitch * DtoR);
  float gyro_yaw = attitude_yaw + attitude_yawSpeed * dt;
  // 计算来自小车的参考偏航角
  float refYaw = attitude_PreCarYaw + QD4310_GetAngle();
  // 互补滤波融合数据
  float error = refYaw - gyro_yaw;
  if(error > 180.0f) error -= 360.0f;
  if(error < -180.0f) error += 360.0f;
  // attitude_yaw = gyro_yaw + alpha * error;
  attitude_yaw = gyro_yaw;
  if(attitude_yaw > 180.0f) attitude_yaw -= 360.0f;
  if(attitude_yaw < -180.0f) attitude_yaw += 360.0f;
}

void Attitude_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length)
{
  static uint8_t init = 0;
  static float last_carYaw = 0.0f;

  // 接收来自小车的偏航角信息
  if(ide == CAN_ID_STD && id == 0x7FD) {
    if(length == 4) {
      float carYaw = *(float*)data;
      if(init == 0) {
        init = 1;
        last_carYaw = carYaw;
      }
      if(fabsf(last_carYaw - carYaw) > 180.0f) {
        if(carYaw < last_carYaw) {
          last_carYaw -= 360.0f;
        } else {
          last_carYaw += 360.0f;
        }
      }
      float carYaw_speed = (carYaw - last_carYaw) / 10.0f;
      last_carYaw = carYaw;
      float perYaw = carYaw + carYaw_speed * 80.0f;
      while(perYaw > 180.0f) {
        perYaw -= 360.0f;
      }
      while(perYaw < -180.0f) {
        perYaw += 360.0f;
      }
      attitude_PreCarYaw = perYaw;
    }
  }
}
