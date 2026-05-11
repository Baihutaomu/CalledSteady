#include "bsp_camera_port.h"

#include "bsp_camera.h"
#include "usart.h"

#define RX_BUFFER_SIZE 128

uint8_t console_port_rxBuffer[RX_BUFFER_SIZE];

void Camera_Port_Init(void)
{
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, console_port_rxBuffer, RX_BUFFER_SIZE);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}

void Camera_Port_Transmit(uint8_t *data, uint32_t length)
{
  HAL_UART_Transmit_DMA(&huart3, data, length);
}

void Camera_Port_ReceiveCallback(uint32_t length)
{
  Camera_ReceiveCallback(console_port_rxBuffer, length);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, console_port_rxBuffer, RX_BUFFER_SIZE);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}
