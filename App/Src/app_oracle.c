#include "app_oracle.h"

#include "arm_math.h"
#include "algo_vector.h"
#include <string.h>
#include "bsp_oled.h"
#include "math.h"

#include "bsp_timer.h"

#define WINDOW_SIZE 128
#define MAX_ITER 128

uint8_t oracle_startCalculation = 0;

void Oracle_Init(void)
{

}

void Oracle_Process_1(void)
{

}

void Oracle_Process_2(void)
{

}

void Oracle_Process_3(void)
{

}

void Oracle_Process_4(void)
{

}

typedef struct {
  float t;     // 观测时刻 (s)
  float ox, oy, oz; // 观测点位置 O
  float dx, dy, dz; // 观测方向单位向量 d
} ObsData;

// 15组标准测试数据
ObsData test_data[15] = {
  {0.0f, -0.5018f, -1.2664f, 1.8226f,  0.4180f, 0.8882f,  0.1907f},
  {0.5f,  1.8029f, -0.7830f, 0.5116f,  0.3123f, 0.8511f,  0.4220f},
  {1.0f,  0.9280f,  0.0990f, 0.1952f,  0.4342f, 0.7161f,  0.5464f},
  {1.5f,  0.3946f, -0.2722f, 2.8467f,  0.5926f, 0.6665f,  0.4523f},
  {2.0f, -1.3759f, -0.8351f, 2.8969f,  0.7455f, 0.5434f,  0.3859f},
  {2.5f, -1.3760f,  0.4474f, 2.4252f,  0.8521f, 0.4030f,  0.3339f},
  {3.0f, -1.7677f, -1.4420f, 0.9138f,  0.8546f, 0.4446f,  0.2682f},
  {3.5f,  1.4647f, -0.8314f, 0.2930f,  0.8261f, 0.5245f,  0.2059f},
  {4.0f,  0.4045f, -0.5346f, 2.0527f,  0.8214f, 0.5674f, -0.0577f},
  {4.5f,  0.8323f, -0.1757f, 1.3205f,  0.7217f, 0.6866f, -0.0880f},
  {5.0f, -1.9177f,  1.1407f, 0.3661f,  0.7419f, 0.6704f, -0.0109f},
  {5.5f,  1.8796f, -1.2013f, 1.4855f,  0.3791f, 0.9254f, -0.0009f},
  {6.0f,  1.3298f,  0.0569f, 0.1032f,  0.3573f, 0.9034f,  0.2370f},
  {6.5f, -1.1506f,  0.3697f, 2.7280f,  0.4952f, 0.8417f,  0.2154f},
  {7.0f, -1.2727f, -1.8142f, 0.7763f,  0.4667f, 0.7851f,  0.4071f}
};

void Oracle_Process(void)
{
  // static float32_t R = 0.105f;
  static float32_t R = 5.0f;

  static Vector O[WINDOW_SIZE];     // 所有观测点
  static Vector d[WINDOW_SIZE];     // 所有观测线方向向量
  static float32_t t[WINDOW_SIZE];  // 所有观测时刻
  static float32_t M[WINDOW_SIZE][3*3];   // 只与观测有关的中间变量矩阵

  static Vector E[WINDOW_SIZE];
  static Vector J[WINDOW_SIZE][6];

  static uint32_t curDataVolume = 0;// 当前数据量，装满滑动窗口前随读取数据次数递增
  static uint32_t curIndex = 0;  // 当次数据索引

  if(oracle_startCalculation) {
    oracle_startCalculation = 0;

    Timer_Start();

    curDataVolume = 0;
    curIndex = 0;
    for(uint32_t i = 0; i < 15; ++i) {
      // 获取测量值
      O[curIndex] = (Vector){test_data[i].ox, test_data[i].oy, test_data[i].oz};
      d[curIndex] = (Vector){test_data[i].dx, test_data[i].dy, test_data[i].dz};
      t[curIndex] = test_data[i].t;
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
    }

    // // 获取当次测量值
    // O[curIndex] = (Vector){0.0f, 0.0f, 0.0f};
    // d[curIndex] = (Vector){0.0f, 0.0f, 0.0f};
    // t[curIndex] = 0.0f;
    // // 计算M
    // M[curIndex][0] = 1.0f - d[curIndex].x * d[curIndex].x;
    // M[curIndex][1] =      - d[curIndex].x * d[curIndex].y;
    // M[curIndex][2] =      - d[curIndex].x * d[curIndex].z;
    // M[curIndex][3] =      - d[curIndex].y * d[curIndex].x;
    // M[curIndex][4] = 1.0f - d[curIndex].y * d[curIndex].y;
    // M[curIndex][5] =      - d[curIndex].y * d[curIndex].z;
    // M[curIndex][6] =      - d[curIndex].z * d[curIndex].x;
    // M[curIndex][7] =      - d[curIndex].z * d[curIndex].y;
    // M[curIndex][8] = 1.0f - d[curIndex].z * d[curIndex].z;
    // // 递增数据量
    // if(curDataVolume < WINDOW_SIZE) {
    //   ++curDataVolume;
    // }
    // // 递增curIndex
    // if(++curIndex >= WINDOW_SIZE) {
    //   curIndex = 0;
    // }
    // // 至此得到了所有参与当次运算的数据

    uint32_t err_cnt = 0;
    uint32_t iter_cnt = 0;

    // 选择迭代初始参数
    // float32_t xc = 8.0f;
    // float32_t yc = 13.0f;
    // float32_t zc = 3.1f;
    // float32_t alpha = 0.5f;
    // float32_t omega = 1.3f;
    // float32_t phi0 = 0.3f;
    float32_t xc = 8.0f;
    float32_t yc = 12.0f;
    float32_t zc = 4.0f;
    float32_t alpha = 0.5f;
    float32_t omega = 1.2f;
    float32_t phi0 = 0.1f;
    // 开始迭代优化参数
    for(uint32_t iter = 0; iter < MAX_ITER; ++iter) {
      ++iter_cnt;
      // 计算当前参数下的总误差向量E和总雅可比矩阵J
      float32_t sin_alpha = sinf(alpha);
      float32_t cos_alpha = cosf(alpha);
      for(uint32_t i = 0; i < curDataVolume; ++i) {
        float32_t phi_i = omega * t[i] + phi0;
        float32_t sin_phi_i = sinf(phi_i);
        float32_t cos_phi_i = cosf(phi_i);
        Vector Pi;
        // 计算Pi
        Pi.x = xc - R * cos_phi_i * sin_alpha;
        Pi.y = yc + R * cos_phi_i * sin_alpha;
        Pi.z = zc + R * sin_phi_i;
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
        ++err_cnt;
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
      xc += delta_xc;
      yc += delta_yc;
      zc += delta_zc;
      alpha += delta_alpha;
      omega += delta_omega;
      phi0 += delta_phi0;

      // 如果步长很短，就推出循环
      if(fabsf(delta_xc) < 1e-4 &&
         fabsf(delta_yc) < 1e-4 &&
         fabsf(delta_zc) < 1e-4 &&
         fabsf(delta_alpha) < 1e-4 &&
         fabsf(delta_omega) < 1e-4 &&
         fabsf(delta_phi0) < 1e-4) {
        break;
      }
    }

    // 迭代完成，理论上获得了最优参数


    // 保存参数

    uint16_t time = Timer_Stop() / 10;
    OLED_Printf(1, 1, "C(%+03.0f,%+03.0f,%+03.0f)", xc, yc, zc);
    OLED_Printf(2, 1, "a:%+07.4f,w:%+04.1f", alpha, omega);
    OLED_Printf(3, 1, "p0:%+04.1f,t:%dms", phi0, time);
    OLED_Printf(4, 1, "cnt:%d,size:%d", iter_cnt, curDataVolume);
  }
}

void Oracle_Tick(void)
{
  static uint32_t counter = 0;

  if(++counter >= 1000) {
    counter = 0;

    oracle_startCalculation = 1;
  }
}
