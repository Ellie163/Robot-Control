#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

void Motor_Init(void);
void Motor_SetSpeed(int16_t speed);
void Motor_Stop(void);
void Motor_Enable(void);

#endif