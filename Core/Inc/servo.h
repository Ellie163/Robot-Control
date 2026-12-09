
#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* Servo initialization */
void Servo_Init(void);

/* Set servo target angle */
void Servo_SetYaw(uint16_t angle);
void Servo_SetPitch(uint16_t angle);

/* Software PWM periodic update */
void Servo_Tick(void);

#endif
