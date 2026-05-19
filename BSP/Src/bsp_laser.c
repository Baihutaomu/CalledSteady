#include "bsp_laser.h"

uint32_t laser_timer = 0;

void Laser_On(void)
{
  laser_timer = 0;
  HAL_GPIO_WritePin(LASER_GPIO_Port, LASER_Pin, GPIO_PIN_RESET);
}

void Laser_Off(void)
{
  laser_timer = 0;
  HAL_GPIO_WritePin(LASER_GPIO_Port, LASER_Pin, GPIO_PIN_SET);
}

void Laser_DelayOn(uint32_t ms)
{
  laser_timer = ms;
}

void Laser_Tick(void)
{
  if(laser_timer) {
    if(--laser_timer == 0) {
      Laser_On();
    }
  }
}
