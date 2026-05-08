#include "algo_vector.h"

Vector Vector_Add(Vector a, Vector b)
{
  return (Vector){a.x + b.x, a.y + b.y, a.z + b.z};
}

Vector Vector_Sub(Vector a, Vector b)
{
  return (Vector){a.x - b.x, a.y - b.y, a.z - b.z};
}

Vector Vector_Mul(Vector a, float k)
{
  return (Vector){a.x * k, a.y * k, a.z * k};
}

Vector Vector_Div(Vector a, float k)
{
  return (Vector){a.x / k, a.y / k, a.z / k};
}

float Vector_Dot(Vector a, Vector b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vector Vector_Cross(Vector a, Vector b)
{
  return (Vector){a.y * b.z - a.z * b.y,
                  a.z * b.x - a.x * b.z,
                  a.x * b.y - a.y * b.x};
}
