#include "bsp_camera.h"

#include "bsp_camera_port.h"

int16_t camera_laser_x = 118;
int16_t camera_laser_y = 129;

int16_t camera_target_x;
int16_t camera_target_y;
uint16_t camera_frameHead;
uint32_t camera_frameLength;
uint32_t camera_frameCount;

void Camera_Init(void)
{
  Camera_Port_Init();
}

void Camera_GetError(int16_t *x, int16_t *y)
{
  if(x) *x = (int16_t)(camera_target_x - camera_laser_x);
  if(y) *y = (int16_t)(camera_target_y - camera_laser_y);
}

uint16_t Camera_GetFrameHead(void)
{
  return camera_frameHead;
}

uint32_t Camera_GetFrameLength(void)
{
  return camera_frameLength;
}

uint32_t Camera_GetFrameCount(void)
{
  return camera_frameCount;
}

void Camera_SetLaserPosition(int16_t x, int16_t y)
{
  camera_laser_x = x;
  camera_laser_y = y;
}

void Camera_ReceiveCallback(uint8_t *data, uint32_t length)
{
  camera_frameLength = length;
  if(length >= 2) {
    camera_frameHead = *(uint16_t*)data;
  }
  if(length == 8 && camera_frameHead == 0xB3B3) {
    ++camera_frameCount;
    camera_target_x = (int16_t)((data[3] << 8) | data[2]);
    camera_target_y = (int16_t)((data[5] << 8) | data[4]);
  }
}
