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
  if(++counter >= 1) {
    counter = 0;

    if(aim) {
      // 计算瞄准方向
      Vector cur = Coordinate_Get();
      Vector dir = Vector_Sub(aim_target, cur);

      // 计算瞄准角度
      float target_yaw = Vector_Yaw(dir) / DtoR;
      float target_pitch = Vector_Pitch(dir) / DtoR;

      // 设定角度
      Gimbal_SetYaw(target_yaw);
      Gimbal_SetPitch(target_pitch);
    }
  }
}
