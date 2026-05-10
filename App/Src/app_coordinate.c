#include "app_coordinate.h"

#include "app_attitude.h"

#define DtoR 0.01745329f

const Vector coordinate_gimbalOffset = {-0.07513f, 0.0f, 0.167f};

Vector coordinate;

void Coordinate_Init(void)
{
  coordinate = coordinate_gimbalOffset;
}

Vector Coordinate_Get(void)
{
  return coordinate;
}

void Coordinate_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length)
{
  static uint8_t init = 0;
  static Vector last_car_pos;

  if(ide == CAN_ID_STD && id == 0x7FE) {
    if(length == 8) {
      Vector car_pos = {((float*)data)[0], ((float*)data)[1], 0.0f};
      if(init == 0) {
        init = 1;
        last_car_pos = car_pos;
      }
      Vector car_speed = Vector_Div(Vector_Sub(car_pos, last_car_pos) ,10.0f);
      last_car_pos = car_pos;
      Vector prePos = Vector_Add(car_pos, Vector_Mul(car_speed, 100.0f));
      float rad = Attitude_GetCarYaw() * DtoR;
      coordinate = Vector_Add(prePos,
        Vector_Rotate_Z(coordinate_gimbalOffset, rad));
    }
  }
}
