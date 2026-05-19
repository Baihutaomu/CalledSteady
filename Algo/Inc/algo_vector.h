#ifndef ALGO_VECTOR_H
#define ALGO_VECTOR_H

#include <stdint.h>

typedef struct {
  float x;
  float y;
  float z;
} Vector;

Vector Vector_Add(Vector a, Vector b);
Vector Vector_Sub(Vector a, Vector b);
Vector Vector_Mul(Vector a, float k);
Vector Vector_Div(Vector a, float k);
float Vector_Dot(Vector a, Vector b);
Vector Vector_Cross(Vector a, Vector b);

Vector Vector_Rotate_Z(Vector a, float rad);

float Vector_Yaw(Vector a);
float Vector_Pitch(Vector a);

#endif
