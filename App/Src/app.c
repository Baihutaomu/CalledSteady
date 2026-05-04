#include "app.h"

#include "usart.h"
#include "i2c.h"
#include "tim.h"
#include "gpio.h"
#include "bsp_key.h"
#include "bsp_oled.h"
#include "bsp_console.h"

void App_Init(void)
{
  // 初始化OLED
  OLED_Init();
  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);

  OLED_Printf(1, 1, "Hello World");
}

void App_Process(void)
{
  static uint8_t key1 = 0, key2 = 0, key3 = 0;

  if(Key_Clicked(KEY_1)) {
    ++key1;
  }
  if(Key_Clicked(KEY_2)) {
    ++key2;
  }
  if(Key_Clicked(KEY_3)) {
    ++key3;
  }

  OLED_Printf(2, 1, "%d %d %d", key1, key2, key3);
}

void App_Tick(void)
{
  Key_Tick();

  static uint32_t counter = 0;
  if(++counter >= 1000) {
    counter = 0;

    Console_Printf("Hello World\r\n");
  }
}
