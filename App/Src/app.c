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
      if(mode < 4) {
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
      // 设置模式给Aim
      OLED_Printf(3, 1, "Aim start");
      Aim_SetMode(mode);
      // 开启目标拟合
      OLED_Printf(4, 1, "Oracle start");
      Oracle_Start(mode);
      // 一段时间后开启激光
      Laser_DelayOn(1000);
      break;
    }
    OLED_Printf(1, 1, "Mode: %d", mode);
  }
  OLED_Clear();
  OLED_Printf(1, 1, "Hello Mode: %d", mode);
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

  Oracle_Process();
}

void App_Tick(void)
{
  Key_Tick();
  Laser_Tick();

  // 更新陀螺仪数据和姿态
  MPU6050_Update();
  Attitude_Update(0.001f);

  // 定时开启目标轨迹拟合
  Oracle_Tick();

  // 云台计算和瞄准
  Aim_Tick();
  Gimbal_Tick();
}
