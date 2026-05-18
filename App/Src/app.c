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
#include "bsp_camera.h"
#include "app_oracle.h"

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

  OLED_Clear();
  OLED_Printf(1, 1, "Hello Delay");

  HAL_Delay(2000);

  // 初始化摄像机接口
  Camera_Init();

  // 开启激光
  // Laser_On();

  OLED_Clear();
  OLED_Printf(1, 1, "Hello Matrix");

  // Gimbal_SetYaw(90.0f, 0.0f);

  Oracle_Init();

  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);
}

void App_Process(void)
{
  static int16_t laser_x = 119;
  static int16_t laser_y = 128;

  if(Key_Clicked(KEY_1)) {
    Aim_SetTarget((Vector){-1.0f, 0.4f, 0.35f});
  }
  if(Key_Clicked(KEY_2)) {
    Laser_Off();
  }
  if(Key_Clicked(KEY_3)) {
    Laser_On();
  }

  Camera_SetLaserPosition(laser_x, laser_y);

  // OLED_Printf(2, 1, "pit:   %+06.1f", Attitude_GetPitch());
  // OLED_Printf(3, 1, "yawV:  %+06.1f", Attitude_GetYawSpeed());
  // OLED_Printf(4, 1, "pitV:  %+06.1f", Attitude_GetPitchSpeed());

  // int16_t x, y;
  // Camera_GetError(&x, &y);
  // uint16_t h = Camera_GetFrameHead();
  // OLED_Printf(1, 1, "cnt:%d", Camera_GetFrameCount());
  // OLED_Printf(2, 1, "h:0x%X", h);
  // OLED_Printf(3, 1, "l:%d      ", Camera_GetFrameLength());
  // OLED_Printf(4, 1, "x:%+04d, y:%+04d", x, y);

  Oracle_Process();
}

void App_Tick(void)
{
  Key_Tick();

  // 更新陀螺仪数据和姿态
  MPU6050_Update();
  Attitude_Update(0.001f);

  // 定时开启目标轨迹拟合
  Oracle_Tick();

  // 云台计算和瞄准
  Aim_Tick();
  // Gimbal_Tick();

  static uint32_t counter = 0;
  if(++counter >= 100) {
    counter = 0;

    // float yaw = Attitude_GetYaw();
    // Console_Printf("%f\r\n", yaw);
  }
}
