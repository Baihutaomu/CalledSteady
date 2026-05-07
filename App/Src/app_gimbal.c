#include "app_gimbal.h"

#include "bsp_qd4310.h"
#include "bsp_dmh3510.h"
#include "app_attitude.h"
#include "algo_pid.h"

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
  .output_max = 500.0f,
  .output_min = -500.0f,
};

void Gimbal_Init(void)
{
  gimbal_pid_pitch.target = 10.0f;
  gimbal_pid_yaw.target = 0.0f;
}

void Gimbal_SetPitch(float Pitch)
{

}

void Gimbal_SetYaw(float yaw)
{

}

void Gimbal_Tick(void)
{
  static uint32_t counter_pitch = 0, counter_yaw = 0;

  if(++counter_yaw >= 1) {
    counter_yaw = 0;

    // 偏航角pid
    gimbal_pid_yaw.actual = Attitude_GetYaw();
    PID_Update(&gimbal_pid_yaw);
    QD4310_SetSpeed(gimbal_pid_yaw.output);

    // 俯仰角pid
    gimbal_pid_pitch.actual = Attitude_GetPitch();
    PID_Update(&gimbal_pid_pitch);
    DMH3510_SetSpeed(-gimbal_pid_pitch.output);
  }

  if(++counter_pitch >= 10) {
    counter_pitch = 0;
  }
}
