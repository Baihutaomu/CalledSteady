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

uint16_t app_time;

char app_cameraMode[][7] = {
  "No tar",
  "Ready "
};
char app_gimbalMode[][16] = {
  "Test           ",
  "C:S T:S        ",
  "C:S T:D        ",
  "C:D T:S        ",
  "C:D T:D        ",
  "Calibrate laser"
};

void App_Init(void)
{
  // 启动控制台串口
  Console_Start();
  // 初始化OLED
  OLED_Init();
  // 初始化CAN
  CAN_Init();

  // 等待电源稳定后初始化电机和陀螺仪
  OLED_Printf(1, 1, "Motor init...");
  HAL_Delay(1000);
  // 初始化云台大电机
  QD4310_Init();
  // 初始化云台小电机
  DMH3510_Init();
  OLED_Clear();
  // 初始化陀螺仪
  OLED_Printf(1, 1, "MPU init...");
  MPU6050_Init();
  OLED_Clear();

  // 初始化摄像机接口
  OLED_Printf(1, 1, "Camera init...");
  HAL_Delay(2000);
  Camera_Init();
  OLED_Clear();

  // 初始化姿态模块
  Attitude_Init();
  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);

  // 选择模式
  uint8_t mode = 0;
  while(1) {
    if(Key_Clicked(KEY_1)) {
      if(mode < 5) {
        ++mode;
      }
      // Laser_On();
    }
    if(Key_Clicked(KEY_2)) {
      if(mode > 0) {
        --mode;
      }
      // Laser_Off();
    }
    if(Key_Clicked(KEY_3)) {
      // 开启云台姿态闭环控制
      OLED_Printf(2, 1, "Gimbal start");
      Gimbal_Init();
      // 如果是模式1，主动寻找靶子
      if(mode == 1) {
        if(!Camera_Ready()) {
          Gimbal_SetPitch(5.0f, 0.0f);
          float tar_yaw = Attitude_GetYaw();
          while(1) {
            Gimbal_SetYaw(tar_yaw, 0.001f);
            tar_yaw += 0.2f;
            if(Camera_Ready()) {
              break;
            }
            HAL_Delay(1);
          }
        }
      } else {  // 否则等待手动寻找靶子
        OLED_Printf(2, 1, "Waiting camera");
        while(!Camera_Ready());
      }
      // 设置模式给Aim
      OLED_Printf(3, 1, "Aim start");
      Aim_SetMode(mode);
      // 开启目标拟合
      OLED_Printf(4, 1, "Oracle start");
      Oracle_Start(mode);
      // 一段时间后开启激光
      Laser_DelayOn(1000);

      // 如果为模式5，启动激光校准程序
      if(mode == 5) {
        OLED_Clear();
        uint8_t cursor = 0;
        while(1) {
          if(Key_Clicked(KEY_1)) {
            switch(cursor) {
              case 0: *Aim_GetLaserXPtr() += 1.0f; break;
              case 1: *Aim_GetLaserY80Ptr() += 1.0f; break;
              case 2: *Aim_GetLaserY140Ptr() += 1.0f; break;
            }
          }
          if(Key_Clicked(KEY_2)) {
            switch(cursor) {
              case 0: *Aim_GetLaserXPtr() -= 1.0f; break;
              case 1: *Aim_GetLaserY80Ptr() -= 1.0f; break;
              case 2: *Aim_GetLaserY140Ptr() -= 1.0f; break;
            }
          }
          if(Key_Clicked(KEY_3)) {
            if(++cursor >= 3) {
              cursor = 0;
            }
          }
          switch(cursor) {
            case 0: Aim_SetMode(5); break;
            case 1: Aim_SetMode(80); break;
            case 2: Aim_SetMode(140); break;
          }
          OLED_Printf(1, 1, " X: %05.1f", *Aim_GetLaserXPtr());
          OLED_Printf(2, 1, " Y80: %05.1f", *Aim_GetLaserY80Ptr());
          OLED_Printf(3, 1, " Y140: %05.1f", *Aim_GetLaserY140Ptr());
          OLED_Printf(cursor + 1, 1, ">");
          HAL_Delay(10);
        }
      }

      break;
    }
    OLED_Printf(1, 1, "Mode: %d", mode);
    OLED_Printf(2, 1, "%s", app_gimbalMode[mode]);
    OLED_Printf(3, 1, "Camera: %s", app_cameraMode[Camera_Ready()]);
  }
  OLED_Clear();
  OLED_Printf(1, 1, "Gimbal Mode: %d", mode);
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
}

void App_Tick(void)
{
  Key_Tick();
  Laser_Tick();

  // 更新陀螺仪数据和姿态
  MPU6050_Update();
  Attitude_Update(0.001f);

  // 云台计算和瞄准
  Aim_Tick();
  Gimbal_Tick();
}
