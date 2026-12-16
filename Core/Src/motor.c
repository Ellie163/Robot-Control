#include "motor.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;


/* Limit speed to -100 ~ 100 */
static int16_t Motor_LimitSpeed(int16_t speed)
{
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;

    return speed;
}


/* Set PWM output for one motor */
static void Motor_SetPWM(TIM_HandleTypeDef *htim,
                         int16_t speed)
{
    uint32_t arr;
    uint32_t pwm;
    uint32_t magnitude;

    speed = Motor_LimitSpeed(speed);

    arr = __HAL_TIM_GET_AUTORELOAD(htim);

    magnitude = (speed >= 0) ?
                (uint32_t)speed :
                (uint32_t)(-(int32_t)speed);

    pwm = magnitude * (arr + 1) / 100;

    if (speed > 0)
    {
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, pwm);
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, 0);
    }
    else if (speed < 0)
    {
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, pwm);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, 0);
    }
}


/* Initialize both motors */
void Motor_Init(void)
{
    /* Disable both motor drivers initially */
    HAL_GPIO_WritePin(GPIOB,
        MOTOR_R_EN_Pin | MOTOR_L_EN_Pin |
        RIGHT_R_EN_Pin | RIGHT_L_EN_Pin,
        GPIO_PIN_RESET);

    /* Set all PWM outputs to zero */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

    /* Start left motor PWM: TIM2 */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

    /* Start right motor PWM: TIM1 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
}


/* Set left motor speed: TIM2 */
void Motor_SetLeftSpeed(int16_t speed)
{
    Motor_SetPWM(&htim2, speed);
}


/* Set right motor speed: TIM1 */
void Motor_SetRightSpeed(int16_t speed)
{
   /* Reverse direction for mirrored motor mounting */
    Motor_SetPWM(&htim1, -speed);
}


/* Set both motors to the same speed */
void Motor_SetBothSpeed(int16_t speed)
{
    Motor_SetLeftSpeed(speed);
    Motor_SetRightSpeed(speed);
}


/* Original interface: keep old calls working */
void Motor_SetSpeed(int16_t speed)
{
    Motor_SetBothSpeed(speed);
}


/* Enable both BTS7960 drivers */
void Motor_Enable(void)
{
    HAL_GPIO_WritePin(GPIOB,
        MOTOR_R_EN_Pin | MOTOR_L_EN_Pin |
        RIGHT_R_EN_Pin | RIGHT_L_EN_Pin,
        GPIO_PIN_SET);
}


/* Stop both motors */
void Motor_Stop(void)
{
    /* Set PWM duty cycles to zero */
    Motor_SetBothSpeed(0);

    /* Disable both motor drivers */
    HAL_GPIO_WritePin(GPIOB,
        MOTOR_R_EN_Pin | MOTOR_L_EN_Pin |
        RIGHT_R_EN_Pin | RIGHT_L_EN_Pin,
        GPIO_PIN_RESET);
}

/* Enable left motor driver */
void Motor_EnableLeft(void)
{
    HAL_GPIO_WritePin(GPIOB,
        MOTOR_R_EN_Pin | MOTOR_L_EN_Pin,
        GPIO_PIN_SET);
}


/* Enable right motor driver */
void Motor_EnableRight(void)
{
    HAL_GPIO_WritePin(GPIOB,
        RIGHT_R_EN_Pin | RIGHT_L_EN_Pin,
        GPIO_PIN_SET);
}


/* Stop left motor */
void Motor_StopLeft(void)
{
    Motor_SetLeftSpeed(0);

    HAL_GPIO_WritePin(GPIOB,
        MOTOR_R_EN_Pin | MOTOR_L_EN_Pin,
        GPIO_PIN_RESET);
}


/* Stop right motor */
void Motor_StopRight(void)
{
    Motor_SetRightSpeed(0);

    HAL_GPIO_WritePin(GPIOB,
        RIGHT_R_EN_Pin | RIGHT_L_EN_Pin,
        GPIO_PIN_RESET);
}