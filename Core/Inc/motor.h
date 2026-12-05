#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

/* Motor initialization */
void Motor_Init(void);

/* Independent motor speed control: -100 to 100 */
void Motor_SetLeftSpeed(int16_t speed);
void Motor_SetRightSpeed(int16_t speed);

/* Control both motors with the same speed */
void Motor_SetBothSpeed(int16_t speed);

/* Keep compatibility with the original interface */
void Motor_SetSpeed(int16_t speed);

/* Motor driver control */
void Motor_Enable(void);
void Motor_Stop(void);

void Motor_EnableLeft(void);
void Motor_EnableRight(void);

void Motor_StopLeft(void);
void Motor_StopRight(void);

#endif