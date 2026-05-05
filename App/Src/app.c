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
  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);

  OLED_Printf(1, 1, "Hello World");

  float f1 = 12.34f;
  OLED_Printf(3, 1, "%f", f1);
  uint32_t i = *(uint32_t*)&f1;
  float f2 = *(float*)&i;
  OLED_Printf(4, 1, "%f", f2);
}

void App_Process(void)
{
  static uint8_t key1 = 0, key2 = 0, key3 = 0;

  if(Key_Clicked(KEY_1)) {
    ++key1;
    DMH3510_Save();
  }
  if(Key_Clicked(KEY_2)) {
    ++key2;
  }
  if(Key_Clicked(KEY_3)) {
    ++key3;
    DMH3510_Test();
  }

  OLED_Printf(2, 1, "%d %d %d", key1, key2, key3);
}

void App_Tick(void)
{
  Key_Tick();

  static uint32_t counter = 0;
  if(++counter >= 1000) {
    counter = 0;

    // uint8_t state = QD4310_GetState();
    // float current = QD4310_GetCurrent();
    // float speed = QD4310_GetSpeed();
    // float angle = QD4310_GetAngle();
    // Console_Printf("state:%d, current:%f, speed:%f, angle:%f\r\n",
    //   state, current, speed, angle);

    // DMH3510_Enable();
    // DMH3510_Test();
  }
}
