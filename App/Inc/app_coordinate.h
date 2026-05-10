#ifndef APP_COORDINATE_H
#define APP_COORDINATE_H

#include "main.h"
#include "algo_vector.h"

void Coordinate_Init(void);
Vector Coordinate_Get(void);

void Coordinate_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length);

#endif
