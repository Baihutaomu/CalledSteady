#ifndef ALGO_FILTER_H
#define ALGO_FILTER_H

#include <stdint.h>

float Filter_Mean(float input, float *list, uint32_t size);
float Filter_Complementary(float low_freq, float high_freq, float alpha);
float Filter_Complementary_Error(
  float low_freq, float high_freq, float alpha, float error);

#endif
