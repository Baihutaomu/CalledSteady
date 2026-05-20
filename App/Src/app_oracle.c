#include "app_oracle.h"

#include "arm_math.h"
#include "algo_vector.h"
#include <string.h>
#include "bsp_oled.h"
#include "math.h"
#include "app_aim.h"
#include "bsp_camera.h"

#include "bsp_timer.h"

#define PtoD 0.147f
#define DtoR 0.01745329f

#define WINDOW_SIZE 64
#define MAX_ITER 64

#define R 0.105f
// #define R 5.0f

typedef struct {
  float t;     // 观测时刻 (s)
  float xo, yo, zo; // 观测点位置 O
  float xd, yd, zd; // 观测方向单位向量 d
} ObsData_t;

typedef struct {
  float xc, yc, zc; // 圆心位置 C
  float alpha;  // 圆平面偏航角 α
  float omega;  // 角速度 ω
  float phi0;   // 初相位 Φ0
} CirData_t;

// const CirData_t oracle_initCircle_mode2 = {
//   .xc = 0.0f,
//   .yc = 1.4f,
//   .zc = 0.45f,
//   .alpha = 0.0f,
//   .omega = 0.0f,
//   .phi0 = 0.0f
// };
const Vector oracle_initPoint_mode3 = {
  .x = -1.0f,
  .y = 0.4f,
  .z = 0.35f
};
const Vector oracle_initPoint_mode4 = {
  .x = -1.0f,
  .y = 0.4f,
  .z = 0.35f
};
// const CirData_t oracle_initCircle_mode4 = {
//   .xc = -1.0f,
//   .yc = 0.4f,
//   .zc = 0.45f,
//   .alpha = 0.0f,
//   .omega = 0.0f,
//   .phi0 = 0.0f
// };

uint8_t oracle_mode = 100;
uint8_t oracle_startCalculation = 0;

Vector oracle_targetPoint;
CirData_t oracle_targetCircle;

uint8_t oracle_modelUpdate = 0;

void Oracle_Start(uint8_t mode)
{
  oracle_mode = mode;

  Aim_SetTarget(oracle_initPoint_mode3, 0);

  // switch(oracle_mode) {
  //   case 3: {
  //     oracle_targetPoint = oracle_initPoint_mode3;
  //     break;
  //   }
  //   case 4: {
  //     // oracle_targetCircle = oracle_initCircle_mode4;
  //     oracle_targetPoint = oracle_initPoint_mode4;
  //     break;
  //   }
  // }
}

uint8_t Oracle_CircleIllegal(const CirData_t *c)
{
  uint8_t ret = 0;
  switch(oracle_mode) {
    case 2: {
      if(c->xc > 0.5f || c->xc < -0.5f) ret = 1;
      if(c->yc > 1.9f || c->yc < 0.9f) ret = 1;
      if(c->zc > 0.95f || c->zc < -0.05f) ret = 1;
      break;
    }
    case 4: {
      if(c->xc > -0.5f || c->xc < -1.5f) ret = 1;
      if(c->yc > 0.9f || c->yc < -0.1f) ret = 1;
      if(c->zc > 0.95f || c->zc < -0.05f) ret = 1;
      break;
    }
  }
  return ret;
}

uint8_t Oracle_FittingCircle(const ObsData_t *input, CirData_t *output)
{
  static Vector O[WINDOW_SIZE];     // 所有观测点
  static Vector d[WINDOW_SIZE];     // 所有观测线方向向量
  static float32_t t[WINDOW_SIZE];  // 所有观测时刻
  static float32_t M[WINDOW_SIZE][3*3];   // 只与观测有关的中间变量矩阵

  static Vector E[WINDOW_SIZE];
  static Vector J[WINDOW_SIZE][6];

  static uint32_t curDataVolume = 0;// 当前数据量，装满滑动窗口前随读取数据次数递增
  static uint32_t curIndex = 0;  // 当次数据索引

  // 获取当次测量值
  O[curIndex] = (Vector){input->xo, input->yo, input->zo};
  d[curIndex] = (Vector){input->xd, input->yd, input->zd};
  t[curIndex] = input->t;
  // 计算M
  M[curIndex][0] = 1.0f - d[curIndex].x * d[curIndex].x;
  M[curIndex][1] =      - d[curIndex].x * d[curIndex].y;
  M[curIndex][2] =      - d[curIndex].x * d[curIndex].z;
  M[curIndex][3] =      - d[curIndex].y * d[curIndex].x;
  M[curIndex][4] = 1.0f - d[curIndex].y * d[curIndex].y;
  M[curIndex][5] =      - d[curIndex].y * d[curIndex].z;
  M[curIndex][6] =      - d[curIndex].z * d[curIndex].x;
  M[curIndex][7] =      - d[curIndex].z * d[curIndex].y;
  M[curIndex][8] = 1.0f - d[curIndex].z * d[curIndex].z;
  // 递增数据量
  if(curDataVolume < WINDOW_SIZE) {
    ++curDataVolume;
  }
  // 递增curIndex
  if(++curIndex >= WINDOW_SIZE) {
    curIndex = 0;
  }
  // 至此得到了所有参与当次运算的数据

  uint32_t iter_cnt = 0;

  // 开始迭代优化参数
  for(uint32_t iter = 0; iter < MAX_ITER; ++iter) {
    ++iter_cnt;
    // 计算当前参数下的总误差向量E和总雅可比矩阵J
    float32_t sin_alpha = sinf(output->alpha);
    float32_t cos_alpha = cosf(output->alpha);
    for(uint32_t i = 0; i < curDataVolume; ++i) {
      float32_t phi_i = output->omega * t[i] + output->phi0;
      float32_t sin_phi_i = sinf(phi_i);
      float32_t cos_phi_i = cosf(phi_i);
      Vector Pi;
      // 计算Pi
      Pi.x = output->xc - R * cos_phi_i * sin_alpha;
      Pi.y = output->yc + R * cos_phi_i * sin_alpha;
      Pi.z = output->zc + R * sin_phi_i;
      // 计算E
      Vector OP = Vector_Sub(Pi, O[i]);
      E[i].x = M[i][0] * OP.x + M[i][1] * OP.y + M[i][2] * OP.z;
      E[i].y = M[i][3] * OP.x + M[i][4] * OP.y + M[i][5] * OP.z;
      E[i].z = M[i][6] * OP.x + M[i][7] * OP.y + M[i][8] * OP.z;
      // 计算J
      J[i][0].x = M[i][0];
      J[i][0].y = M[i][3];
      J[i][0].z = M[i][6];
      J[i][1].x = M[i][1];
      J[i][1].y = M[i][4];
      J[i][1].z = M[i][7];
      J[i][2].x = M[i][2];
      J[i][2].y = M[i][5];
      J[i][2].z = M[i][8];
      float alpha_x = -R * cos_phi_i * cos_alpha;
      float alpha_y = -R * cos_phi_i * sin_alpha;
      J[i][3].x = M[i][0] * alpha_x + M[i][1] * alpha_y;
      J[i][3].y = M[i][3] * alpha_x + M[i][4] * alpha_y;
      J[i][3].z = M[i][6] * alpha_x + M[i][7] * alpha_y;
      float omega_x = R * t[i] * sin_phi_i * sin_alpha;
      float omega_y = -R * t[i] * sin_phi_i * cos_alpha;
      float omega_z = R * t[i] * cos_phi_i;
      J[i][4].x = M[i][0] * omega_x + M[i][1] * omega_y + M[i][2] * omega_z;
      J[i][4].y = M[i][3] * omega_x + M[i][4] * omega_y + M[i][5] * omega_z;
      J[i][4].z = M[i][6] * omega_x + M[i][7] * omega_y + M[i][8] * omega_z;
      float phi0_x = R * sin_phi_i * sin_alpha;
      float phi0_y = -R *sin_phi_i * cos_alpha;
      float phi0_z = R * cos_phi_i;
      J[i][5].x = M[i][0] * phi0_x + M[i][1] * phi0_y + M[i][2] * phi0_z;
      J[i][5].y = M[i][3] * phi0_x + M[i][4] * phi0_y + M[i][5] * phi0_z;
      J[i][5].z = M[i][6] * phi0_x + M[i][7] * phi0_y + M[i][8] * phi0_z;
    }

    // 计算H矩阵
    float32_t H_data[6*6];
    arm_matrix_instance_f32 H;
    arm_mat_init_f32(&H, 6, 6, H_data);
    for(float32_t *p = H_data; p < H_data + 6*6; ++p) {
      *p = 0.0f;
    }
    // 累加H对角线以上的部分
    for(uint32_t i = 0; i < curDataVolume; ++i) {
      // 第0行 (row=0, col=0..5)
      H_data[0] += J[i][0].x * J[i][0].x + J[i][0].y * J[i][0].y + J[i][0].z * J[i][0].z; // (0,0)
      H_data[1] += J[i][0].x * J[i][1].x + J[i][0].y * J[i][1].y + J[i][0].z * J[i][1].z; // (0,1)
      H_data[2] += J[i][0].x * J[i][2].x + J[i][0].y * J[i][2].y + J[i][0].z * J[i][2].z; // (0,2)
      H_data[3] += J[i][0].x * J[i][3].x + J[i][0].y * J[i][3].y + J[i][0].z * J[i][3].z; // (0,3)
      H_data[4] += J[i][0].x * J[i][4].x + J[i][0].y * J[i][4].y + J[i][0].z * J[i][4].z; // (0,4)
      H_data[5] += J[i][0].x * J[i][5].x + J[i][0].y * J[i][5].y + J[i][0].z * J[i][5].z; // (0,5)
      // 第1行 (row=1, col=1..5)
      H_data[7]  += J[i][1].x * J[i][1].x + J[i][1].y * J[i][1].y + J[i][1].z * J[i][1].z; // (1,1)
      H_data[8]  += J[i][1].x * J[i][2].x + J[i][1].y * J[i][2].y + J[i][1].z * J[i][2].z; // (1,2)
      H_data[9]  += J[i][1].x * J[i][3].x + J[i][1].y * J[i][3].y + J[i][1].z * J[i][3].z; // (1,3)
      H_data[10] += J[i][1].x * J[i][4].x + J[i][1].y * J[i][4].y + J[i][1].z * J[i][4].z; // (1,4)
      H_data[11] += J[i][1].x * J[i][5].x + J[i][1].y * J[i][5].y + J[i][1].z * J[i][5].z; // (1,5)
      // 第2行 (row=2, col=2..5)
      H_data[14] += J[i][2].x * J[i][2].x + J[i][2].y * J[i][2].y + J[i][2].z * J[i][2].z; // (2,2)
      H_data[15] += J[i][2].x * J[i][3].x + J[i][2].y * J[i][3].y + J[i][2].z * J[i][3].z; // (2,3)
      H_data[16] += J[i][2].x * J[i][4].x + J[i][2].y * J[i][4].y + J[i][2].z * J[i][4].z; // (2,4)
      H_data[17] += J[i][2].x * J[i][5].x + J[i][2].y * J[i][5].y + J[i][2].z * J[i][5].z; // (2,5)
      // 第3行 (row=3, col=3..5)
      H_data[21] += J[i][3].x * J[i][3].x + J[i][3].y * J[i][3].y + J[i][3].z * J[i][3].z; // (3,3)
      H_data[22] += J[i][3].x * J[i][4].x + J[i][3].y * J[i][4].y + J[i][3].z * J[i][4].z; // (3,4)
      H_data[23] += J[i][3].x * J[i][5].x + J[i][3].y * J[i][5].y + J[i][3].z * J[i][5].z; // (3,5)
      // 第4行 (row=4, col=4..5)
      H_data[28] += J[i][4].x * J[i][4].x + J[i][4].y * J[i][4].y + J[i][4].z * J[i][4].z; // (4,4)
      H_data[29] += J[i][4].x * J[i][5].x + J[i][4].y * J[i][5].y + J[i][4].z * J[i][5].z; // (4,5)
      // 第5行 (row=5, col=5)
      H_data[35] += J[i][5].x * J[i][5].x + J[i][5].y * J[i][5].y + J[i][5].z * J[i][5].z; // (5,5)
    }
    // 赋值H对角线以下的部分
    for(uint32_t r = 0; r < 6; ++r) {
      for(uint32_t c = r + 1; c < 6; ++c) {
        H_data[c*6 + r] = H_data[r*6 + c];
      }
    }
    // 计算H的逆矩阵invH
    float32_t invH_data[6*6];
    arm_matrix_instance_f32 invH;
    arm_mat_init_f32(&invH, 6, 6, invH_data);
    // 调用DSP库计算逆矩阵
    arm_status status = arm_mat_inverse_f32(&H, &invH);
    if(status != ARM_MATH_SUCCESS) {
      return 1;
    }

    // 计算b向量
    float32_t b[6];
    for(float32_t *p = b; p < b + 6; ++p) {
      *p = 0.0f;
    }
    for(uint32_t i = 0; i < curDataVolume; ++i) {
      b[0] -= J[i][0].x * E[i].x + J[i][0].y * E[i].y + J[i][0].z * E[i].z;
      b[1] -= J[i][1].x * E[i].x + J[i][1].y * E[i].y + J[i][1].z * E[i].z;
      b[2] -= J[i][2].x * E[i].x + J[i][2].y * E[i].y + J[i][2].z * E[i].z;
      b[3] -= J[i][3].x * E[i].x + J[i][3].y * E[i].y + J[i][3].z * E[i].z;
      b[4] -= J[i][4].x * E[i].x + J[i][4].y * E[i].y + J[i][4].z * E[i].z;
      b[5] -= J[i][5].x * E[i].x + J[i][5].y * E[i].y + J[i][5].z * E[i].z;
    }

    // 迭代参数的变化量
    float32_t delta_xc = invH_data[0] * b[0] +
      invH_data[1] * b[1] + invH_data[2] * b[2] +
      invH_data[3] * b[3] + invH_data[4] * b[4] + invH_data[5] * b[5];
    float32_t delta_yc = invH_data[6] * b[0] +
      invH_data[7] * b[1] + invH_data[8] * b[2] +
      invH_data[9] * b[3] + invH_data[10] * b[4] + invH_data[11] * b[5];
    float32_t delta_zc = invH_data[12] * b[0] +
      invH_data[13] * b[1] + invH_data[14] * b[2] +
      invH_data[15] * b[3] + invH_data[16] * b[4] + invH_data[17] * b[5];
    float32_t delta_alpha = invH_data[18] * b[0] +
      invH_data[19] * b[1] + invH_data[20] * b[2] +
      invH_data[21] * b[3] + invH_data[22] * b[4] + invH_data[23] * b[5];
    float32_t delta_omega = invH_data[24] * b[0] +
      invH_data[25] * b[1] + invH_data[26] * b[2] +
      invH_data[27] * b[3] + invH_data[28] * b[4] + invH_data[29] * b[5];
    float32_t delta_phi0 = invH_data[30] * b[0] +
      invH_data[31] * b[1] + invH_data[32] * b[2] +
      invH_data[33] * b[3] + invH_data[34] * b[4] + invH_data[35] * b[5];
    // 调节迭代参数
    output->xc += delta_xc;
    output->yc += delta_yc;
    output->zc += delta_zc;
    output->alpha += delta_alpha;
    output->omega += delta_omega;
    output->phi0 += delta_phi0;

    // 如果步长很短，就推出循环
    if(fabsf(delta_xc) < 1e-3 &&
       fabsf(delta_yc) < 1e-3 &&
       fabsf(delta_zc) < 1e-3 &&
       fabsf(delta_alpha) < 1e-3 &&
       fabsf(delta_omega) < 1e-3 &&
       fabsf(delta_phi0) < 1e-3) {
      // 迭代完成，理论上获得了最优参数
      if(Oracle_CircleIllegal(output)) {
        return 1;
      }
      return 0;
    }
  }
  // 最终也没完成拟合
  // 如果最终得数含有NaN，放弃本次拟合
  if(isnanf(output->xc) || isnanf(output->yc) || isnanf(output->zc) ||
     isnanf(output->alpha) || isnanf(output->omega) || isnanf(output->phi0)) {
    return 1;
  }
  // 如果最终的圆参数过于离谱，放弃本次拟合
  if(Oracle_CircleIllegal(output)) {
    return 1;
  }
  // 否则保留本次结果
  return 0;
}

void Oracle_Process(void)
{
  if(oracle_startCalculation) {
    oracle_startCalculation = 0;

    Timer_Start();

    // 获取观测数据
    int16_t target_x, target_y;
    float pitch, yaw;
    ObsData_t obsData;
    Camera_GetTarPos(&target_x, &target_y);
    Camera_GetAttitude(&pitch, &yaw);
    Vector position = Camera_GetPosition();
    obsData.t = (float)Camera_GetTime() / 1000.0f;
    obsData.xo = position.x;
    obsData.yo = position.y;
    obsData.zo = position.z;
    // 计算单位方向向量
    float real_pitch = pitch + ((float)target_x - Aim_GetLaserX()) * PtoD;
    float real_yaw = yaw + ((float)target_y - Aim_GetLaserY()) * PtoD;
    Vector d = {1.0f, 0.0f, 0.0f};
    d = Vector_Rotate_Z(d, real_yaw * DtoR);
    float sin_p = sinf(real_pitch * DtoR);
    float cos_p = cosf(real_pitch * DtoR);
    d = (Vector){d.x * cos_p, d.y * cos_p, sin_p};
    obsData.xd = d.x;
    obsData.yd = d.y;
    obsData.zd = d.z;

    // 根据模式进行目标点拟合
    switch(oracle_mode) {
      case 2: {   // 静止状态对圆进行拟合
        // CirData_t cirData = oracle_initCircle_mode2;
        // if(!Oracle_FittingCircle(&obsData, &cirData)) {
        //   oracle_targetCircle = cirData;
        //   oracle_modelUpdate = 1;
        // }
        break;
      }
      case 3: {
        oracle_targetPoint = oracle_initPoint_mode3;
        break;
      }
      case 4: {   // 移动状态对圆进行拟合
        // CirData_t cirData = oracle_initCircle_mode4;
        // if(!Oracle_FittingCircle(&obsData, &cirData)) {
        //   oracle_targetCircle = cirData;
        //   oracle_modelUpdate = 1;
        // }
        break;
      }
    }

    OLED_Printf(2, 1, "time: %dms  ", Timer_Stop() / 10);
    OLED_Printf(3, 1, "%+04.1f,%+04.1f,%+04.1f",
      oracle_targetCircle.xc, oracle_targetCircle.yc, oracle_targetCircle.zc);
  }
}

void Oracle_Tick(void)
{
  static uint32_t counter = 1000;

  if(oracle_mode != 100) {
    // 计算此时的目标点
    // switch(oracle_mode) {
    //   case 1: case 3:{
    //     // 直接将目标点设为瞄准目标
    //     Aim_SetTarget(oracle_targetPoint, 0);
    //     break;
    //   }
    //   case 2: case 4: {
    //     // 用目标圆和当前时刻计算目标点
    //     float32_t t = (float32_t)HAL_GetTick() / 1000.0f;
    //     float32_t sin_phi = sinf(oracle_targetCircle.omega * t + oracle_targetCircle.phi0);
    //     float32_t cos_phi = cosf(oracle_targetCircle.omega * t + oracle_targetCircle.phi0);
    //     float32_t sin_alpha = sinf(oracle_targetCircle.alpha);
    //     float32_t cos_alpha = cosf(oracle_targetCircle.alpha);
    //     Vector targetPoint;
    //     targetPoint.x = oracle_targetCircle.xc - R * cos_phi * sin_alpha;
    //     targetPoint.y = oracle_targetCircle.yc + R * cos_phi * cos_alpha;
    //     targetPoint.z = oracle_targetCircle.zc + R * sin_phi;
    //     Aim_SetTarget(targetPoint, oracle_modelUpdate);
    //     oracle_modelUpdate = 0;
    //     break;
    //   }
    //   case 0: {
    //     Aim_SetTarget((Vector){0.0f, 0.0f, 0.0f}, 0);
    //   }
    // }

    // // 定时启动拟合计算
    // if(++counter >= 1000) {
    //   counter = 0;
    //   oracle_startCalculation = 1;
    // }
  }
}
