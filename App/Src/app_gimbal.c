#include "app_gimbal.h"

#include "bsp_qd4310.h"
#include "bsp_dmh3510.h"
#include "app_attitude.h"
#include "algo_pid.h"
#include <math.h>

struct PID_t gimbal_pid_pitch = {
  .kp = 2.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 10.0f,
  .output_min = -10.0f,
};

struct PID_t gimbal_pid_yaw = {
  .kp = 8.0f,
  .ki = 0.0f,
  .kd = 400.0f,
  .output_max = 30.0f,
  .output_min = -30.0f,
};

void Gimbal_Init(void)
{
  gimbal_pid_pitch.target = Attitude_GetPitch();
  gimbal_pid_yaw.target = Attitude_GetYaw();
}

void Gimbal_SetPitch(float pitch)
{
  gimbal_pid_pitch.target = pitch;
}

void Gimbal_SetYaw(float yaw)
{
  while(yaw > 180.0f) {
    yaw -= 360.0f;
  }
  while(yaw < -180.0f) {
    yaw += 360.0f;
  }
  gimbal_pid_yaw.target = yaw;
}

float Gimbal_GetPitch(void)
{
  return gimbal_pid_pitch.target;
}

float Gimbal_GetYaw(void)
{
  return gimbal_pid_yaw.target;
}

void Gimbal_Tick(void)
{
  static uint32_t counter;

  if(++counter >= 1) {
    counter = 0;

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
    QD4310_SetSpeed(gimbal_pid_yaw.output);

    // 俯仰角pid
    gimbal_pid_pitch.actual = Attitude_GetPitch();
    PID_Update(&gimbal_pid_pitch);
    DMH3510_SetSpeed(-gimbal_pid_pitch.output);
  }
}
