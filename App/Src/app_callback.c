#include "main.h"
#include "app.h"
#include "bsp_console_port.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM7) {    // 主Tick中断，每1ms执行一次
    App_Tick();
  }
}

// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
// {
//   if(huart->Instance == UART5) {
//     Console_Port_ReceiveCallback(Size);
//   }
// }
