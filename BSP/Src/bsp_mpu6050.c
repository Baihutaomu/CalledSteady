#include "bsp_mpu6050.h"

#include "bsp_mpu6050_port.h"

#define MPU6050_REG_AUX_VDDIO            0x01
#define MPU6050_REG_SMPLRT_DIV           0x19
#define MPU6050_REG_CONFIG               0x1A
#define MPU6050_REG_GYRO_CONFIG          0x1B
#define MPU6050_REG_ACCEL_CONFIG         0x1C
#define MPU6050_REG_FF_THR               0x1D
#define MPU6050_REG_FF_DUR               0x1E
#define MPU6050_REG_MOT_THR              0x1F
#define MPU6050_REG_MOT_DUR              0x20
#define MPU6050_REG_ZRMOT_THR            0x21
#define MPU6050_REG_ZRMOT_DUR            0x22
#define MPU6050_REG_FIFO_EN              0x23
#define MPU6050_REG_I2C_MST_CTRL         0x24
#define MPU6050_REG_I2C_SLV0_ADDR        0x25
#define MPU6050_REG_I2C_SLV0_REG         0x26
#define MPU6050_REG_I2C_SLV0_CTRL        0x27
#define MPU6050_REG_I2C_SLV1_ADDR        0x28
#define MPU6050_REG_I2C_SLV1_REG         0x29
#define MPU6050_REG_I2C_SLV1_CTRL        0x2A
#define MPU6050_REG_I2C_SLV2_ADDR        0x2B
#define MPU6050_REG_I2C_SLV2_REG         0x2C
#define MPU6050_REG_I2C_SLV2_CTRL        0x2D
#define MPU6050_REG_I2C_SLV3_ADDR        0x2E
#define MPU6050_REG_I2C_SLV3_REG         0x2F
#define MPU6050_REG_I2C_SLV3_CTRL        0x30
#define MPU6050_REG_I2C_SLV4_ADDR        0x31
#define MPU6050_REG_I2C_SLV4_REG         0x32
#define MPU6050_REG_I2C_SLV4_DO          0x33
#define MPU6050_REG_I2C_SLV4_CTRL        0x34
#define MPU6050_REG_I2C_SLV4_DI          0x35
#define MPU6050_REG_I2C_MST_STATUS       0x36
#define MPU6050_REG_INT_PIN_CFG          0x37
#define MPU6050_REG_INT_ENABLE           0x38
#define MPU6050_REG_INT_STATUS           0x3A
#define MPU6050_REG_ACCEL_XOUT_H         0x3B
#define MPU6050_REG_ACCEL_XOUT_L         0x3C
#define MPU6050_REG_ACCEL_YOUT_H         0x3D
#define MPU6050_REG_ACCEL_YOUT_L         0x3E
#define MPU6050_REG_ACCEL_ZOUT_H         0x3F
#define MPU6050_REG_ACCEL_ZOUT_L         0x40
#define MPU6050_REG_TEMP_OUT_H           0x41
#define MPU6050_REG_TEMP_OUT_L           0x42
#define MPU6050_REG_GYRO_XOUT_H          0x43
#define MPU6050_REG_GYRO_XOUT_L          0x44
#define MPU6050_REG_GYRO_YOUT_H          0x45
#define MPU6050_REG_GYRO_YOUT_L          0x46
#define MPU6050_REG_GYRO_ZOUT_H          0x47
#define MPU6050_REG_GYRO_ZOUT_L          0x48
#define MPU6050_REG_EXT_SENS_DATA_00     0x49
#define MPU6050_REG_EXT_SENS_DATA_01     0x4A
#define MPU6050_REG_EXT_SENS_DATA_02     0x4B
#define MPU6050_REG_EXT_SENS_DATA_03     0x4C
#define MPU6050_REG_EXT_SENS_DATA_04     0x4D
#define MPU6050_REG_EXT_SENS_DATA_05     0x4E
#define MPU6050_REG_EXT_SENS_DATA_06     0x4F
#define MPU6050_REG_EXT_SENS_DATA_07     0x50
#define MPU6050_REG_EXT_SENS_DATA_08     0x51
#define MPU6050_REG_EXT_SENS_DATA_09     0x52
#define MPU6050_REG_EXT_SENS_DATA_10     0x53
#define MPU6050_REG_EXT_SENS_DATA_11     0x54
#define MPU6050_REG_EXT_SENS_DATA_12     0x55
#define MPU6050_REG_EXT_SENS_DATA_13     0x56
#define MPU6050_REG_EXT_SENS_DATA_14     0x57
#define MPU6050_REG_EXT_SENS_DATA_15     0x58
#define MPU6050_REG_EXT_SENS_DATA_16     0x59
#define MPU6050_REG_EXT_SENS_DATA_17     0x5A
#define MPU6050_REG_EXT_SENS_DATA_18     0x5B
#define MPU6050_REG_EXT_SENS_DATA_19     0x5C
#define MPU6050_REG_EXT_SENS_DATA_20     0x5D
#define MPU6050_REG_EXT_SENS_DATA_21     0x5E
#define MPU6050_REG_EXT_SENS_DATA_22     0x5F
#define MPU6050_REG_EXT_SENS_DATA_23     0x60
#define MPU6050_REG_MOT_DETECT_STATUS    0x61
#define MPU6050_REG_I2C_SLV0_DO          0x63
#define MPU6050_REG_I2C_SLV1_DO          0x64
#define MPU6050_REG_I2C_SLV2_DO          0x65
#define MPU6050_REG_I2C_SLV3_DO          0x66
#define MPU6050_REG_I2C_MST_DELAY_CTRL   0x67
#define MPU6050_REG_SIGNAL_PATH_RESET    0x68
#define MPU6050_REG_MOT_DETECT_CTRL      0x69
#define MPU6050_REG_USER_CTRL            0x6A
#define MPU6050_REG_PWR_MGMT_1           0x6B
#define MPU6050_REG_PWR_MGMT_2           0x6C
#define MPU6050_REG_FIFO_COUNTH          0x72
#define MPU6050_REG_FIFO_COUNTL          0x73
#define MPU6050_REG_FIFO_R_W             0x74
#define MPU6050_REG_WHO_AM_I             0x75

const float mpu6050_gyro_offset_x = 4.43444f;
const float mpu6050_gyro_offset_y = 2.23848f;
const float mpu6050_gyro_offset_z = -0.323702f;

const float mpu6050_accel_offset_x = -0.119f;
const float mpu6050_accel_offset_y = 0.0f;
const float mpu6050_accel_offset_z = 0.142f;

const float mpu6050_accel_scale_x = 0.9930487f;
const float mpu6050_accel_scale_y = 1.0f;
const float mpu6050_accel_scale_z = 0.9671180f;

float mpu6050_accel_raw_x;
float mpu6050_accel_raw_y;
float mpu6050_accel_raw_z;
float mpu6050_gyro_raw_x;
float mpu6050_gyro_raw_y;
float mpu6050_gyro_raw_z;

void MPU6050_Init(void)
{
  MPU6050_Port_Init();

  uint8_t command = 0x01; // 使用x轴陀螺仪作为时钟源
  MPU6050_Port_Write(MPU6050_REG_PWR_MGMT_1, &command, 1);
  command = 0x00; // 配置无陀螺仪或加速度计待机
  MPU6050_Port_Write(MPU6050_REG_PWR_MGMT_2, &command, 1);
  command = 0x07; // 配置陀螺仪采样8分频，陀螺仪采样率=8kHz/8=1kHz
  MPU6050_Port_Write(MPU6050_REG_SMPLRT_DIV, &command, 1);
  command = 0x00; // 不使用外部同步引脚；不使用数字低通滤波器（此时陀螺仪输出频率=8kHz）
  MPU6050_Port_Write(MPU6050_REG_CONFIG, &command, 1);
  command = 0x18; // 陀螺仪：不启动自检；满量程±2000°/s
  MPU6050_Port_Write(MPU6050_REG_GYRO_CONFIG, &command, 1);
  command = 0x00; // 加速度计：不启动自检；满量程±2g；不启动高通滤波器
  MPU6050_Port_Write(MPU6050_REG_ACCEL_CONFIG, &command, 1);

  HAL_Delay(500);

  MPU6050_Update();
}

void MPU6050_GetAccel(float *x, float *y, float *z)
{
  if(x) *x = (mpu6050_accel_raw_x + mpu6050_accel_offset_x) * mpu6050_accel_scale_x;
  if(y) *y = (mpu6050_accel_raw_y + mpu6050_accel_offset_y) * mpu6050_accel_scale_y;
  if(z) *z = (mpu6050_accel_raw_z + mpu6050_accel_offset_z) * mpu6050_accel_scale_z;
}

void MPU6050_GetAccelRaw(float *x, float *y, float *z)
{
  if(x) *x = mpu6050_accel_raw_x;
  if(y) *y = mpu6050_accel_raw_y;
  if(z) *z = mpu6050_accel_raw_z;
}

void MPU6050_GetGyro(float *x, float *y, float *z)
{
  if(x) *x = mpu6050_gyro_raw_x + mpu6050_gyro_offset_x;
  if(y) *y = mpu6050_gyro_raw_y + mpu6050_gyro_offset_y;
  if(z) *z = mpu6050_gyro_raw_z + mpu6050_gyro_offset_z;
}

void MPU6050_GetGyroRaw(float *x, float *y, float *z)
{
  if(x) *x = mpu6050_gyro_raw_x;
  if(y) *y = mpu6050_gyro_raw_y;
  if(z) *z = mpu6050_gyro_raw_z;
}

void MPU6050_Update(void)
{
  uint8_t rxData[14];
  MPU6050_Port_Read(MPU6050_REG_ACCEL_XOUT_H, rxData, 14);
  mpu6050_accel_raw_x =
    (float)(int16_t)(rxData[0] << 8 | rxData[1]) / 32767.0f * 2.0f;
  mpu6050_accel_raw_y =
    (float)(int16_t)(rxData[2] << 8 | rxData[3]) / 32767.0f * 2.0f;
  mpu6050_accel_raw_z =
    (float)(int16_t)(rxData[4] << 8 | rxData[5]) / 32767.0f * 2.0f;
  mpu6050_gyro_raw_x =
    (float)(int16_t)(rxData[8] << 8 | rxData[9]) / 32767.0f * 2000.0f;
  mpu6050_gyro_raw_y =
    (float)(int16_t)(rxData[10] << 8 | rxData[11]) / 32767.0f * 2000.0f;
  mpu6050_gyro_raw_z =
    (float)(int16_t)(rxData[12] << 8 | rxData[13]) / 32767.0f * 2000.0f;
}
