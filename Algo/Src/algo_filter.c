#include "algo_filter.h"

float Filter_LowPass(float input, float last_value, float alpha)
{
  return last_value + alpha * (input - last_value);
}

float Filter_Mean(float input, float *list, uint32_t size)
{
  float sum = 0.0f;
  for(uint32_t i = size - 1; i > 0; --i) {
    list[i] = list[i - 1];
    sum += list[i];
  }
  list[0] = input;
  sum += list[0];

  return sum / (float)size;
}

float Filter_Complementary(float low_freq, float high_freq, float alpha)
{
  // return alpha * low_freq + (1.0f - alpha) * high_freq;
  return high_freq + alpha * (low_freq - high_freq);
}
