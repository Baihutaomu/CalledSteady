#include "bsp_timer.h"

#include "tim.h"

void Timer_Start(void)
{
  HAL_TIM_Base_Stop(&htim6);
  __HAL_TIM_SET_COUNTER(&htim6, 0);
  HAL_TIM_Base_Start(&htim6);
}

uint16_t Timer_Get(void)
{
  return __HAL_TIM_GET_COUNTER(&htim6);
}

uint16_t Timer_Stop(void)
{
  HAL_TIM_Base_Stop(&htim6);
  return __HAL_TIM_GET_COUNTER(&htim6);
}
