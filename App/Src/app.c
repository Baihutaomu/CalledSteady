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
#include "app_attitude.h"
#include "algo_filter.h"

void App_Init(void)
{
  // 初始化OLED
  OLED_Init();
  // 初始化CAN
  CAN_Init();
  // 初始化云台大电机
  QD4310_Init();
  // 初始化云台小电机
  DMH3510_Init();
  // 开启控制台串口接收
  Console_Start();
  // 初始化陀螺仪
  Attitude_Init();
  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);

  OLED_Printf(1, 1, "Hello Attitude");
}

void App_Process(void)
{
  if(Key_Clicked(KEY_1)) {

  }
  if(Key_Clicked(KEY_2)) {

  }
  if(Key_Clicked(KEY_3)) {

  }

  // Timer_Start();
  // Attitude_Update(0.01f);
  // // MPU6050_Update();
  // uint16_t dt = Timer_Stop();

  // OLED_Printf(4, 1, "dt: %d", dt);

  float acc_x, acc_y, acc_z;
  float gyro_x, gyro_y, gyro_z;
  MPU6050_GetAccel(&acc_x, &acc_y, &acc_z);
  MPU6050_GetGyro(&gyro_x, &gyro_y, &gyro_z);

  // OLED_Printf(2, 1, "acc_x:%+05.2f", acc_x);
  // OLED_Printf(3, 1, "acc_y:%+05.2f", acc_y);
  // OLED_Printf(4, 1, "acc_z:%+05.2f", acc_z);

  // OLED_Printf(2, 1, "gyro_x:%+06.1f", gyro_x);
  // OLED_Printf(3, 1, "gyro_y:%+06.1f", gyro_y);
  // OLED_Printf(4, 1, "gyro_z:%+06.1f", gyro_z);

  OLED_Printf(2, 1, "pitch: %+06.1f", Attitude_GetPitch());
  OLED_Printf(3, 1, "yaw:   %+06.1f", Attitude_GetYaw());
}

void App_Tick(void)
{
  Key_Tick();

  Attitude_Update(0.001f);

  static uint32_t counter = 0;
  // static float x_list[20], y_list[20], z_list[20];
  if(++counter >= 100) {
    counter = 0;

    // float acc_x, acc_y, acc_z;
    // MPU6050_GetAccel(&acc_x, &acc_y, &acc_z);
    // acc_x = Filter_Mean(acc_x, x_list, 20);
    // acc_y = Filter_Mean(acc_y, y_list, 20);
    // acc_z = Filter_Mean(acc_z, z_list, 20);
    // Console_Printf("%f,%f,%f\r\n", acc_x, acc_y, acc_z);

    float yaw = Attitude_GetYaw();
    Console_Printf("%f\r\n", yaw);
  }
}
