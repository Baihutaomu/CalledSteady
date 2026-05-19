#ifndef BSP_LASER_H
#define BSP_LASER_H

#include "main.h"

void Laser_On(void);
void Laser_Off(void);
void Laser_DelayOn(uint32_t ms);

void Laser_Tick(void);

#endif
