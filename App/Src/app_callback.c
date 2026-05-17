#include "main.h"
#include "app.h"
#include "bsp_console_port.h"
#include "bsp_camera_port.h"
#include "bsp_can.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM7) {    // 主Tick中断，每1ms执行一次
    App_Tick();
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart->Instance == USART3) {
    Console_Port_ReceiveCallback(Size);
  }
  if(huart->Instance == UART5) {
    Camera_Port_ReceiveCallback(Size);
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if(hcan->Instance == CAN2) {
    CAN_ReceiveCallback();
  }
}
