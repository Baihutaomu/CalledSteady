#include "bsp_camera.h"

#include "bsp_camera_port.h"
#include "app_attitude.h"
#include "app_coordinate.h"

#define CAMERA_FRAME_HEAD 0xB3B3

int16_t camera_target_x;
int16_t camera_target_y;
float camera_pitch;
float camera_yaw;
Vector camera_position;
uint32_t camera_time;

uint16_t camera_frameHead;
uint32_t camera_frameLength;
uint32_t camera_frameCount;

void Camera_Init(void)
{
  Camera_Port_Init();
}

uint8_t Camera_Ready(void)
{
  return Camera_GetFrameHead() == CAMERA_FRAME_HEAD;
}

void Camera_GetTarPos(int16_t *x, int16_t *y)
{
  if(x) *x = camera_target_x;
  if(y) *y = camera_target_y;
}

void Camera_GetAttitude(float *pitch, float *yaw)
{
  if(pitch) *pitch = camera_pitch;
  if(yaw) *yaw = camera_yaw;
}

Vector Camera_GetPosition(void)
{
  return camera_position;
}

uint32_t Camera_GetTime(void)
{
  return camera_time;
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

void Camera_ReceiveCallback(uint8_t *data, uint32_t length)
{
  camera_frameLength = length;
  if(length >= 2) {
    camera_frameHead = *(uint16_t*)data;
  }
  if(length == 8 && camera_frameHead == CAMERA_FRAME_HEAD) {
    ++camera_frameCount;
    camera_target_x = (int16_t)((data[3] << 8) | data[2]);
    camera_target_y = (int16_t)((data[5] << 8) | data[4]);
    camera_pitch = Attitude_GetPitch();
    camera_yaw = Attitude_GetYaw();
    camera_position = Coordinate_Get();
    camera_time = HAL_GetTick();
  }
}
