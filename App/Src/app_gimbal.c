#include "app_gimbal.h"

#include "bsp_qd4310.h"
#include "bsp_dmh3510.h"
#include "app_attitude.h"
#include "algo_pid.h"
#include "algo_filter.h"
#include <math.h>

struct PID_t gimbal_pid_pitch = {
  // .kp = 40.0f,
  // .ki = 0.0f,
  // .kd = 0.0f,
  // .output_max = 600.0f,
  // .output_min = -600.0f,
  .kp = 1.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 20.0f,
  .output_min = -20.0f,
};

struct PID_t gimbal_pid_yaw = {
  .kp = 160.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 600.0f,
  .output_min = -600.0f,
};

float gimbal_pitch_speed;
float gimbal_yaw_speed;

uint8_t gimbal_run = 0;

void Gimbal_Init(void)
{
  gimbal_pid_pitch.target = Attitude_GetPitch();
  gimbal_pid_yaw.target = Attitude_GetYaw();

  gimbal_run = 1;
}

void Gimbal_SetPitch(float pitch, float dt)
{
  static float last_pitch;

  // 角度限幅至±45°
  if(pitch > 45.0f) {
    pitch = 45.0f;
  }
  if(pitch < -45.0f) {
    pitch = -45.0f;
  }
  gimbal_pid_pitch.target = pitch;

  // 计算目标角速度
  if(dt != 0.0f) {
    float delta_angle = pitch - last_pitch;
    while(delta_angle > 180.0f) {
      delta_angle -= 360.0f;
    }
    while(delta_angle < -180.0f) {
      delta_angle += 360.0f;
    }
    gimbal_pitch_speed = delta_angle / dt;
  } else {
    gimbal_pitch_speed = 0.0f;
  }
  last_pitch = pitch;
}

void Gimbal_SetYaw(float yaw, float dt)
{
  static float last_yaw;

  // 计算目标角度
  while(yaw > 180.0f) {
    yaw -= 360.0f;
  }
  while(yaw < -180.0f) {
    yaw += 360.0f;
  }
  gimbal_pid_yaw.target = yaw;

  // 计算目标角速度
  if(dt != 0.0f) {
    float delta_angle = yaw - last_yaw;
    while(delta_angle > 180.0f) {
      delta_angle -= 360.0f;
    }
    while(delta_angle < -180.0f) {
      delta_angle += 360.0f;
    }
    gimbal_yaw_speed = delta_angle / dt;
  } else {
    gimbal_yaw_speed = 0.0f;
  }
  last_yaw = yaw;
}

float Gimbal_GetTargetPitch(void)
{
  return gimbal_pid_pitch.target;
}

float Gimbal_GetTargetYaw(void)
{
  return gimbal_pid_yaw.target;
}

void Gimbal_Tick(void)
{
  static uint32_t counter_pitch = 0, counter_yaw = 0;

  if(++counter_yaw >= 1) {
    counter_yaw = 0;

    if(gimbal_run) {
      // 偏航角pid
      gimbal_pid_yaw.actual = Attitude_GetYaw();
      if(fabsf(gimbal_pid_yaw.actual - gimbal_pid_yaw.target) > 180.0f) {
        if(gimbal_pid_yaw.actual > gimbal_pid_yaw.target) {
          gimbal_pid_yaw.actual -= 360.0f;
        } else {
          gimbal_pid_yaw.actual += 360.0f;
        }
      }
      if(fabsf(gimbal_pid_yaw.last_actual - gimbal_pid_yaw.actual) > 180.0f) {
        if(gimbal_pid_yaw.last_actual > gimbal_pid_yaw.actual) {
          gimbal_pid_yaw.last_actual -= 360.0f;
        } else {
          gimbal_pid_yaw.last_actual += 360.0f;
        }
      }
      PID_Update(&gimbal_pid_yaw);
      // 计算前馈角速度
      float yaw_speed = (Attitude_GetYawSpeed() - gimbal_yaw_speed) / 6.0f;


      // 设置偏航电机速度
      QD4310_SetSpeed(gimbal_pid_yaw.output - yaw_speed * 20.0f);


      // QD4310_SetSpeed(-yaw_speed * 20);
    }
  }

  if(++counter_pitch >= 1) {
    counter_pitch = 0;

    if(gimbal_run) {
      // 俯仰角pid
      gimbal_pid_pitch.actual = Attitude_GetPitch();
      PID_Update(&gimbal_pid_pitch);
      // 计算前馈角速度
      float pitch_speed = (Attitude_GetPitchSpeed() - gimbal_pitch_speed) / 6.0f;


      // 设置俯仰电机速度
      DMH3510_SetSpeed(-(gimbal_pid_pitch.output));


      // float pitch_ctrl = 0;
      // DMH3510_SetSpeed(-(gimbal_pid_pitch.output - pitch_speed * 40.0f));
      // DMH3510_SetSpeed(pitch_speed * 20);
    }
  }
}
