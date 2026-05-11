#include "app.h"

#include "usart.h"
#include "i2c.h"
#include "tim.h"
#include "gpio.h"
#include "bsp_key.h"
#include "bsp_oled.h"
#include "bsp_console.h"
#include "bsp_can.h"
#include "bsp_qd4310.h"
#include "bsp_dmh3510.h"
#include "bsp_mpu6050.h"
#include "bsp_timer.h"
#include "bsp_laser.h"
#include "app_attitude.h"
#include "algo_filter.h"
#include "app_gimbal.h"
#include "app_coordinate.h"
#include "app_aim.h"

void App_Init(void)
{
  // 启动控制台串口
  Console_Start();
  // 初始化OLED
  OLED_Init();
  // 初始化CAN
  CAN_Init();
  HAL_Delay(1000);
  // 初始化云台大电机
  QD4310_Init();
  // 初始化云台小电机
  DMH3510_Init();
  // 初始化陀螺仪
  MPU6050_Init();
  // 初始化姿态模块
  Attitude_Init();
  // 初始化云台
  Gimbal_Init();
  // 初始化坐标模块
  Coordinate_Init();

  // 开启激光
  // Laser_On();

  OLED_Clear();
  OLED_Printf(1, 1, "Hello Gimbal");

  Aim_SetTarget((Vector){-1.0f, 0.4f, 0.35f});
  // Gimbal_SetYaw(-90.0f, 0.0f);

  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);
}

void App_Process(void)
{
  if(Key_Clicked(KEY_1)) {

  }
  if(Key_Clicked(KEY_2)) {
    Laser_Off();
  }
  if(Key_Clicked(KEY_3)) {
    Laser_On();
  }

  OLED_Printf(2, 1, "pit:   %+06.1f", Attitude_GetPitch());
  OLED_Printf(3, 1, "yawV:  %+06.1f", Attitude_GetYawSpeed());
  OLED_Printf(4, 1, "pitV:  %+06.1f", Attitude_GetPitchSpeed());
}

void App_Tick(void)
{
  Key_Tick();

  // 更新陀螺仪数据和姿态
  MPU6050_Update();
  Attitude_Update(0.001f);

  static float target_angle = -90.0f;
  static float sign = 1.0f;

  // 云台计算和瞄准
  Aim_Tick();
  // Gimbal_SetYaw(target_angle, 0.001f);
  // target_angle += sign * 0.01f;
  // if(target_angle > -60.0f) {
  //   sign = -1.0f;
  // }
  // if(target_angle < -120.0f) {
  //   sign = 1.0f;
  // }
  Gimbal_Tick();

  static uint32_t counter = 0;
  if(++counter >= 100) {
    counter = 0;

    // float yaw = Attitude_GetYaw();
    // Console_Printf("%f\r\n", yaw);
  }
}
