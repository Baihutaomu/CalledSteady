#ifndef BSP_DMH3510_H
#define BSP_DMH3510_H

#include "main.h"

#define DMH3510_ERR_DISABLE         0x0
#define DMH3510_ERR_ENABLE          0x1
#define DMH3510_ERR_OVERVOLTAGE     0x8
#define DMH3510_ERR_UNDERVOLTAGE    0x9
#define DMH3510_ERR_OVERCURRENT     0xA
#define DMH3510_ERR_MOS_OVERTEMP    0xB
#define DMH3510_ERR_COIL_OVERTEMP   0xC
#define DMH3510_ERR_COMM_LOST       0xD
#define DMH3510_ERR_OVERLOAD        0xE

void DMH3510_Init(void);

void DMH3510_Enable(void);
void DMH3510_Disable(void);
void DMH3510_SetSpeed(float speed);

uint8_t DMH3510_GetErr(void);

void DMH3510_Test(void);

void DMH3510_ReceiveCallback(
  uint32_t id, uint32_t ide, uint8_t *data, uint8_t length);

void DMH3510_Save(void);

#endif
