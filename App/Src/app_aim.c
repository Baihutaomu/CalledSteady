#include "app_aim.h"

#include "app_coordinate.h"
#include "app_gimbal.h"

#define DtoR 0.01745329f

uint8_t aim;
Vector aim_target;

void Aim_SetTarget(Vector target)
{
  aim_target = target;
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
      // 计算瞄准方向
      Vector cur = Coordinate_Get();
      Vector dir = Vector_Sub(aim_target, cur);

      // 计算瞄准角度
      float target_yaw = Vector_Yaw(dir) / DtoR;
      float target_pitch = Vector_Pitch(dir) / DtoR;

      // 设定角度
      Gimbal_SetYaw(target_yaw, dt_s);
      Gimbal_SetPitch(target_pitch, dt_s);
    }
  }
}
