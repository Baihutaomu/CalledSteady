#include "app_aim.h"

#include "app_coordinate.h"
#include "app_gimbal.h"
#include "bsp_camera.h"
#include "algo_pid.h"

#define DtoR 0.01745329f

struct PID_t aim_pid_x = {
  .kp = 0.001f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 0.05f,
  .output_min = -0.05f,
};

struct PID_t aim_pid_y = {
  .kp = 0.001f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 0.05f,
  .output_min = -0.05f,
};

float aim_pid_target_pitch = 0.0f;
float aim_pid_target_yaw = 0.0f;

uint8_t aim;
Vector aim_target;

void Aim_SetTarget(Vector target)
{
  aim_target = target;
  // 计算瞄准方向
  Vector cur = Coordinate_Get();
  Vector dir = Vector_Sub(aim_target, cur);
  // 计算瞄准角度
  float point_target_yaw = Vector_Yaw(dir) / DtoR;
  float point_target_pitch = Vector_Pitch(dir) / DtoR;
  // 设定角度
  Gimbal_SetYaw(point_target_yaw, 0.0f);
  Gimbal_SetPitch(point_target_pitch, 0.0f);

  aim = 1;
}

void Aim_Tick(void)
{
  static uint32_t counter = 0;
  static const uint32_t dt_ms = 1;
  static const float dt_s = (float)dt_ms / 1000.0f;

  if(++counter >= dt_ms) {
    counter = 0;

    if(aim) {
      // 目标点控制角度
      // 计算瞄准方向
      Vector cur = Coordinate_Get();
      Vector dir = Vector_Sub(aim_target, cur);
      // 计算瞄准角度
      float point_target_yaw = Vector_Yaw(dir) / DtoR;
      float point_target_pitch = Vector_Pitch(dir) / DtoR;

      // 摄像头误差修正角度
      int16_t ex, ey;
      Camera_GetError(&ex, &ey);
      aim_pid_x.actual = (float)ex;
      aim_pid_y.actual = (float)ey;
      PID_Update(&aim_pid_x);
      PID_Update(&aim_pid_y);
      aim_pid_target_yaw += aim_pid_x.output;
      aim_pid_target_pitch += aim_pid_y.output;

      // 设定角度
      Gimbal_SetYaw(point_target_yaw + aim_pid_target_yaw, dt_s);
      Gimbal_SetPitch(point_target_pitch + aim_pid_target_pitch, dt_s);
      // Gimbal_SetYaw(aim_pid_target_yaw, dt_s);
      // Gimbal_SetPitch(aim_pid_target_pitch, dt_s);
    }
  }
}
