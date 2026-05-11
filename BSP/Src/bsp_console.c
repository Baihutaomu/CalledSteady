#include "bsp_console.h"

#include "bsp_console_port.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "bsp_qd4310.h"
#include "algo_vector.h"
#include "app_coordinate.h"

uint8_t console_receiveData[128];
uint8_t console_received;

// 其他模块的需要被指令修改的变量的声明

void Console_ParseCommand(void)
{
  float f;
  int i;
  if(sscanf((char*)console_receiveData, "speed:%f", &f) == 1) {
    QD4310_SetSpeed(f);
  }
  if(sscanf((char*)console_receiveData, "angle:%f", &f) == 1) {
    QD4310_SetAngle(f);
  }
  if(sscanf((char*)console_receiveData, "state:%d", &i) == 1) {
    if(i) {
      QD4310_Enable();
    } else {
      QD4310_Disable();
    }
  }
}

void Console_Start(void)
{
  Console_Port_Init();
}

void Console_Transmit(uint8_t *data, uint32_t length)
{
  static uint8_t buffer[64];
  memcpy(buffer, data, length);
  Console_Port_Transmit(buffer, length);
}

void Console_Printf(const char *format, ...)
{
  static char string[128];
  va_list arg;
  va_start(arg, format);
  vsprintf(string, format, arg);
  va_end(arg);

  uint32_t length = 0;
  while(string[length] != '\0') {
    ++length;
  }

  Console_Port_Transmit((uint8_t*)string, length);
}

uint8_t *Console_GetReceiveData(void)
{
  return console_receiveData;
}

uint8_t Console_Received(void)
{
  uint8_t ret = 0;
  if(console_received) {
    console_received = 0;
    ret = 1;
  }
  return ret;
}

void Console_SendDebugData(void)
{
  Vector pos = Coordinate_Get();
  Console_Printf("pos:%f:%f:%f\r\n", pos.x, pos.y, pos.z);
}

void Console_ReceiveCallback(uint8_t *data, uint32_t length)
{
  memcpy(console_receiveData, data, length);
  console_receiveData[length] = '\0';
  console_received = 1;

  Console_ParseCommand();
}
