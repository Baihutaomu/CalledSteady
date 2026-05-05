#include "bsp_mpu6050_port.h"

#include "i2c.h"

#define MPU6050_ADDR 0xD0

void MPU6050_Port_Init(void)
{

}

void MPU6050_Port_Write(uint8_t addr, uint8_t *data, uint32_t length)
{
  uint8_t txData[64];
  txData[0] = addr;
  for(uint32_t i = 0; i < length; ++i) {
    txData[i + 1] = data[i];
  }
  HAL_I2C_Master_Transmit(&hi2c1,
    MPU6050_ADDR, txData, length + 1, 100);
}

void MPU6050_Port_Read(uint8_t addr, uint8_t *data, uint32_t length)
{
  HAL_I2C_Master_Transmit(&hi2c1,
    MPU6050_ADDR, &addr, 1, 100);
  HAL_I2C_Master_Receive(&hi2c1,
    MPU6050_ADDR, data, length, 100);
}
