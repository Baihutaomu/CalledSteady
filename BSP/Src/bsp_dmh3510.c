#include "bsp_dmh3510.h"

#include "bsp_can.h"

#include "bsp_console.h"

#define DMH3510_TX_ID 0x003
#define DMH3510_RX_ID 0x003

#define DMH3510_REG_UV_VALUE     0x00
#define DMH3510_REG_KT_VALUE     0x01
#define DMH3510_REG_OT_VALUE     0x02
#define DMH3510_REG_OC_VALUE     0x03
#define DMH3510_REG_ACC          0x04
#define DMH3510_REG_DEC          0x05
#define DMH3510_REG_MAX_SPD      0x06
#define DMH3510_REG_MST_ID       0x07
#define DMH3510_REG_ESC_ID       0x08
#define DMH3510_REG_TIMEOUT      0x09
#define DMH3510_REG_CTRL_MODE    0x0A
#define DMH3510_REG_DAMP         0x0B
#define DMH3510_REG_INERTIA      0x0C
#define DMH3510_REG_HW_VER       0x0D
#define DMH3510_REG_SW_VER       0x0E
#define DMH3510_REG_SN           0x0F
#define DMH3510_REG_NPP          0x10
#define DMH3510_REG_RS           0x11
#define DMH3510_REG_LS           0x12
#define DMH3510_REG_FLUX         0x13
#define DMH3510_REG_GR           0x14
#define DMH3510_REG_PMAX         0x15
#define DMH3510_REG_VMAX         0x16
#define DMH3510_REG_TMAX         0x17
#define DMH3510_REG_I_BW         0x18
#define DMH3510_REG_KP_ASR       0x19
#define DMH3510_REG_KI_ASR       0x1A
#define DMH3510_REG_KP_APR       0x1B
#define DMH3510_REG_KI_APR       0x1C
#define DMH3510_REG_OV_VALUE     0x1D
#define DMH3510_REG_GREF         0x1E
#define DMH3510_REG_DETA         0x1F
#define DMH3510_REG_V_BW         0x20
#define DMH3510_REG_IQ_C1        0x21
#define DMH3510_REG_VL_C1        0x22
#define DMH3510_REG_CAN_BR       0x23
#define DMH3510_REG_SUB_VER      0x24
#define DMH3510_REG_U_OFF        0x32
#define DMH3510_REG_V_OFF        0x33
#define DMH3510_REG_K1           0x34
#define DMH3510_REG_K2           0x35
#define DMH3510_REG_M_OFF        0x36
#define DMH3510_REG_DIR          0x37
#define DMH3510_REG_P_M          0x50
#define DMH3510_REG_XOUT         0x51

enum DMH3510_ReceiveStatus_t {
  DMH3510_RECEIVE_IDLE,
  DMH3510_RECEIVE_WRITE,
  DMH3510_RECEIVE_READ,
};

enum DMH3510_ReceiveStatus_t dmh3510_receive_state;

uint8_t dmh3510_err;
float dmh3510_pos;
float dmh3510_vel;
float dmh3510_t;
float dmh3510_t_mos;
float dmh3510_t_rotor;

uint32_t dmh3510_wdata;
uint32_t dmh3510_rdata;

uint32_t DMH3510_WriteReg(uint8_t addr, uint32_t data)
{
  uint8_t txData[8];
  txData[0] = DMH3510_TX_ID & 0xFF;
  txData[1] = (DMH3510_TX_ID >> 8) & 0xFF;
  txData[2] = 0x55;
  txData[3] = addr;
  txData[4] = data & 0xFF;
  txData[5] = (data >> 8) & 0xFF;
  txData[6] = (data >> 16) & 0xFF;
  txData[7] = (data >> 24) & 0xFF;
  CAN_TransmitData(0x7FF, CAN_ID_STD, txData, 8);

  dmh3510_receive_state = DMH3510_RECEIVE_WRITE;

  while(dmh3510_receive_state != DMH3510_RECEIVE_IDLE);

  return dmh3510_wdata;
}

float DMH3510_WriteReg_Float(uint8_t addr, float data)
{
  uint32_t txData = *(uint32_t*)&data;
  uint32_t data_int = DMH3510_WriteReg(addr, txData);
  return *(float*)&data_int;
}

uint32_t DMH3510_ReadReg(uint8_t addr)
{
  uint8_t txData[4];
  txData[0] = DMH3510_TX_ID & 0xFF;
  txData[1] = (DMH3510_TX_ID >> 8) & 0xFF;
  txData[2] = 0x33;
  txData[3] = addr;
  CAN_TransmitData(0x7FF, CAN_ID_STD, txData, 4);

  dmh3510_receive_state = DMH3510_RECEIVE_READ;

  while(dmh3510_receive_state != DMH3510_RECEIVE_IDLE);

  return dmh3510_rdata;
}

float DMH3510_ReadReg_Float(uint8_t addr)
{
  uint32_t data_int = DMH3510_ReadReg(addr);
  return *(float*)&data_int;
}

void DMH3510_Save(void)
{
  uint8_t txData[4] = {0x00, 0x00, 0xAA, 0x01};
  txData[0] = DMH3510_TX_ID & 0xFF;
  txData[1] = (DMH3510_TX_ID >> 8) & 0xFF;
  CAN_TransmitData(0x7FF, CAN_ID_STD, txData, 4);
}

void DMH3510_Init(void)
{
  DMH3510_Enable();
  HAL_Delay(100);
}

void DMH3510_Enable(void)
{
  uint8_t txData[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  CAN_TransmitData(DMH3510_TX_ID, CAN_ID_STD, txData, 8);
}

void DMH3510_Disable(void)
{
  uint8_t txData[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
  CAN_TransmitData(DMH3510_TX_ID, CAN_ID_STD, txData, 8);
}

void DMH3510_SetSpeed(float speed)
{
  uint8_t *txData = (uint8_t*)&speed;
  CAN_TransmitData(0x200 + DMH3510_TX_ID, CAN_ID_STD, txData, 4);
}

uint8_t DMH3510_GetErr(void)
{
  return dmh3510_err;
}

void DMH3510_Test(void)
{
  // float data1 = DMH3510_ReadReg_Float(DMH3510_REG_UV_VALUE);
  // float data2 = DMH3510_WriteReg_Float(DMH3510_REG_UV_VALUE, 10.1f);
  // Console_Printf("data1:%f, data2:%f\r\n", data1, data2);
  //
  // HAL_Delay(100);
  // DMH3510_Enable();
  // HAL_Delay(100);
  // Console_Printf("err:0x%X\r\n", DMH3510_GetErr());

  float speed = 1.0f;
  uint8_t *txData = (uint8_t*)&speed;
  CAN_TransmitData(0x200 + DMH3510_TX_ID, CAN_ID_STD, txData, 4);
}

void DMH3510_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length)
{
  if(ide == CAN_ID_STD && id == DMH3510_RX_ID) {
    switch(dmh3510_receive_state) {
      case DMH3510_RECEIVE_IDLE: {
      receive_ctrl_frame:
        if(length == 8) {
          dmh3510_err = data[0] >> 4;

        }
        break;
      }
      case DMH3510_RECEIVE_WRITE: { // 接收写入反馈帧
        if(length == 8 &&
          (data[0] | (data[1] << 8)) == DMH3510_TX_ID &&
          data[2] == 0x55) {  // 确认接收到写入反馈帧
          dmh3510_wdata = data[4];
          dmh3510_wdata |= (data[5] << 8);
          dmh3510_wdata |= (data[6] << 16);
          dmh3510_wdata |= (data[7] << 24);
          dmh3510_receive_state = DMH3510_RECEIVE_IDLE;
        } else {
          goto receive_ctrl_frame;
        }
        break;
      }
      case DMH3510_RECEIVE_READ: {  // 接收读取反馈帧
        if(length == 8 &&
          (data[0] | (data[1] << 8)) == DMH3510_TX_ID &&
          data[2] == 0x33) {  // 确认接收到读取反馈帧
          dmh3510_rdata = data[4];
          dmh3510_rdata |= (data[5] << 8);
          dmh3510_rdata |= (data[6] << 16);
          dmh3510_rdata |= (data[7] << 24);
          dmh3510_receive_state = DMH3510_RECEIVE_IDLE;
        } else {
          goto receive_ctrl_frame;
        }
        break;
      }
    }
  }
}
