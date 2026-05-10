#include "bsp_qd4310.h"

#include "bsp_can.h"

#define QD4310_CMD_NOP        0x00
#define QD4310_CMD_ENABLE     0x01
#define QD4310_CMD_DISABLE    0x02
#define QD4310_CMD_CURRENT    0x03
#define QD4310_CMD_SPEED      0x04
#define QD4310_CMD_ANGLE      0x05
#define QD4310_CMD_LOW_SPEED  0x06

#define QD4310_ID 0x0

const float qd4310_zeroOffset = 144.4f;

uint8_t qd4310_state;
float qd4310_current;
float qd4310_speed;
float qd4310_angle;

uint8_t qd4310_received;

void QD4310_SendCtrlMsg(uint8_t cmd, uint16_t value)
{
  uint8_t txData[3];
  txData[0] = cmd;
  txData[1] = value & 0xFF;
  txData[2] = (value >> 8) & 0xFF;
  CAN_TransmitData(0x400 + QD4310_ID, CAN_ID_STD, txData, 3);
}

void QD4310_Init(void)
{
  qd4310_received = 0;
  QD4310_Enable();
  while(!qd4310_received);

}

void QD4310_Nop(void)
{
  QD4310_SendCtrlMsg(QD4310_CMD_NOP, 0);
}

void QD4310_Enable(void)
{
  QD4310_SendCtrlMsg(QD4310_CMD_ENABLE, 0);
}

void QD4310_Disable(void)
{
  QD4310_SendCtrlMsg(QD4310_CMD_DISABLE, 0);
}

void QD4310_SetCurrent(float current)
{
  // 输入限幅，将电流限制在-10~10
  if(current > 10.0f) current = 10.0f;
  if(current < -10.0f) current = -10.0f;
  QD4310_SendCtrlMsg(QD4310_CMD_CURRENT, (int16_t)(current / 10.0f * 32767.0f));
}

void QD4310_SetSpeed(float speed)
{
  // 输入限幅，将速度限制在-1000~1000
  if(speed > 1000.0f) speed = 1000.0f;
  if(speed < -1000.0f) speed = -1000.0f;
  QD4310_SendCtrlMsg(QD4310_CMD_SPEED, (int16_t)(speed / 1000.0f * 32767.0f));
}

void QD4310_SetAngle(float angle)
{
  // 输入限幅，将角度限制到0~360
  while(angle > 360.0f) angle -= 360.0f;
  while(angle < 0.0f) angle += 360.0f;
  QD4310_SendCtrlMsg(QD4310_CMD_ANGLE, (uint16_t)(angle / 360.0f * 65535.0f));
}

void QD4310_SetLowSpeed(float speed)
{
  // 输入限幅
  if(speed > 1000.0f) speed = 1000.0f;
  if(speed < -1000.0f) speed = -1000.0f;
  QD4310_SendCtrlMsg(QD4310_CMD_LOW_SPEED, (int16_t)(speed / 1000.0f * 32767.0f));
}

uint8_t QD4310_GetState(void)
{
  return qd4310_state;
}

float QD4310_GetCurrent(void)
{
  return qd4310_current;
}

float QD4310_GetSpeed(void)
{
  return qd4310_speed;
}

float QD4310_GetAngle(void)
{
  return qd4310_angle;
}

void QD4310_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length)
{
  if(ide == CAN_ID_STD && id == 0x500 + QD4310_ID) {
    if(length == 8) {
      if(data[0] & 0x01) {
        qd4310_state = 1;
      } else {
        qd4310_state = 0;
      }
      qd4310_current = (float)(int16_t)(data[2] | (data[3] << 8)) / 32767.0f * 10.0f;
      qd4310_speed = (float)(int16_t)(data[4] | (data[5] << 8)) / 32767.0f * 1000.0f;
      float oriAng = (float)(int16_t)(data[6] | (data[7] << 8)) / 65535.0f * 360.0f;
      oriAng += qd4310_zeroOffset;
      if(oriAng > 180.0f) oriAng -= 360.0f;
      qd4310_angle = oriAng;

      qd4310_received = 1;
    }
  }
}
