#ifndef BSP_QD4310_H
#define BSP_QD4310_H

#include "main.h"

void QD4310_Init(void);

void QD4310_Nop(void);
void QD4310_Enable(void);
void QD4310_Disable(void);
void QD4310_SetCurrent(float current);
void QD4310_SetSpeed(float speed);
void QD4310_SetAngle(float angle);
void QD4310_SetLowSpeed(float speed);

uint8_t QD4310_GetState(void);
float QD4310_GetCurrent(void);
float QD4310_GetSpeed(void);
float QD4310_GetAngle(void);

void QD4310_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length);

#endif
