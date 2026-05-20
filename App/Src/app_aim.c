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

float aim_point_target_pitch = 0.0f;
float aim_point_target_yaw = 0.0f;

float Aim_laser_x = 119.0f;
float Aim_laser_y_80 = 124.0f;
float Aim_laser_y_140 = 130.0f;

uint8_t aim;
Vector aim_target;
uint8_t aim_mode;

void Aim_SetTarget(Vector target, uint8_t updateModel)
{
  if(updateModel) {
    // // 计算新目标点的瞄准方向
    // Vector cur = Coordinate_Get();
    // Vector dir = Vector_Sub(target, cur);
    // // 计算新目标点的瞄准角度
    // float new_yaw = Vector_Yaw(dir) / DtoR;
    // float new_pitch = Vector_Pitch(dir) / DtoR;
    // // 计算当次模型更新的角度变化量
    // float delta_pitch = new_pitch - aim_point_target_pitch;
    // float delta_yaw = new_yaw - aim_point_target_yaw;
    // // 用pid输出角补偿这个剧烈的变化
    // aim_pid_target_pitch -= delta_pitch;
    // aim_pid_target_yaw -= delta_yaw;
  }

  aim_target = target;

  if(!aim) {
    if(aim_mode == 3 || aim_mode == 4) {
      // 计算瞄准方向
      Vector cur = Coordinate_Get();
      Vector dir = Vector_Sub(aim_target, cur);
      // 计算瞄准角度
      float point_target_yaw = Vector_Yaw(dir) / DtoR;
      float point_target_pitch = Vector_Pitch(dir) / DtoR;
      // 设定角度
      Gimbal_SetYaw(point_target_yaw, 0.0f);
      Gimbal_SetPitch(point_target_pitch, 0.0f);
    } else {
      aim_pid_target_yaw = Gimbal_GetTargetYaw();
      aim_pid_target_pitch = Gimbal_GetTargetPitch();
    }
    aim = 1;
  }
}

void Aim_SetMode(uint8_t mode)
{
  aim_mode = mode;
}

// static float laser_x = AIM_LASER_X;
// static float laser_y = AIM_LASER_Y_140;

float Aim_GetLaserX(void)
{
  return Aim_laser_x;
  // return laser_x;
}

float Aim_GetLaserY(void)
{
  if(aim_mode == 80) {
    return Aim_laser_y_80;
  }
  if(aim_mode == 140) {
    return Aim_laser_y_140;
  }
  if(aim_mode == 1 || aim_mode == 2 || aim_mode == 5) {
    return (Aim_laser_y_140 + Aim_laser_y_80) / 2.0f;
  }
  Vector pos = Coordinate_Get();
  return Aim_laser_y_80 + (Aim_laser_y_140 - Aim_laser_y_80) / 0.6f * (pos.x + 0.2f);
  // return laser_y;
}

float *Aim_GetLaserXPtr(void) { return &Aim_laser_x; }
float *Aim_GetLaserY80Ptr(void) { return &Aim_laser_y_80; }
float *Aim_GetLaserY140Ptr(void) { return &Aim_laser_y_140; }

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
      aim_point_target_yaw = Vector_Yaw(dir) / DtoR;
      aim_point_target_pitch = Vector_Pitch(dir) / DtoR;

      // 摄像头误差修正角度
      int16_t tx, ty;
      Camera_GetTarPos(&tx, &ty);
      aim_pid_x.actual = (float)tx - Aim_GetLaserX();
      aim_pid_y.actual = (float)ty - Aim_GetLaserY();
      PID_Update(&aim_pid_x);
      PID_Update(&aim_pid_y);
      aim_pid_target_yaw += aim_pid_x.output;
      aim_pid_target_pitch += aim_pid_y.output;

      // 设定角度
      if(aim_mode == 3 || aim_mode == 4) {
        Gimbal_SetYaw(aim_point_target_yaw + aim_pid_target_yaw, dt_s);
        Gimbal_SetPitch(aim_point_target_pitch + aim_pid_target_pitch, dt_s);
        // Gimbal_SetYaw(aim_point_target_yaw, dt_s);
        // Gimbal_SetPitch(aim_point_target_pitch, dt_s);
      } else {
        Gimbal_SetYaw(aim_pid_target_yaw, dt_s);
        Gimbal_SetPitch(aim_pid_target_pitch, dt_s);
      }
    }
  }
}
