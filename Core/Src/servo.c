
#include "servo.h"

/* Software PWM configuration */
#define SERVO_PERIOD_TICKS  400U
#define SERVO_MIN_TICKS     20U
#define SERVO_MAX_TICKS     40U
#define SERVO_CENTER_TICKS  30U

/* Requested pulse widths */
static volatile uint16_t yaw_ticks = SERVO_CENTER_TICKS;
static volatile uint16_t pitch_ticks = SERVO_CENTER_TICKS;

/* Active pulse widths */
static uint16_t yaw_active_ticks = SERVO_CENTER_TICKS;
static uint16_t pitch_active_ticks = SERVO_CENTER_TICKS;

/* PWM frame counter */
static uint16_t servo_counter = 0;

/* Convert target angle to pulse ticks */
static uint16_t Servo_AngleToTicks(uint16_t angle)
{
    if (angle < 45U)
        angle = 45U;

    if (angle > 135U)
        angle = 135U;

    return SERVO_MIN_TICKS +
           ((uint32_t)(angle - 45U) *
           (SERVO_MAX_TICKS - SERVO_MIN_TICKS)
           + 45U) / 90U;
}

/* Initialize both servos */
void Servo_Init(void)
{
    servo_counter = 0;

    yaw_ticks = SERVO_CENTER_TICKS;
    pitch_ticks = SERVO_CENTER_TICKS;

    HAL_GPIO_WritePin(GPIOB,
                      SERVO_YAW_Pin | SERVO_PITCH_Pin,
                      GPIO_PIN_RESET);
}

/* Set yaw angle */
void Servo_SetYaw(uint16_t angle)
{
    yaw_ticks = Servo_AngleToTicks(angle);
}

/* Set pitch angle */
void Servo_SetPitch(uint16_t angle)
{
    pitch_ticks = Servo_AngleToTicks(angle);
}

/* Called every 50 microseconds */
void Servo_Tick(void)
{
    /* Start a new PWM frame */
    if (servo_counter == 0)
    {
        yaw_active_ticks = yaw_ticks;
        pitch_active_ticks = pitch_ticks;

        GPIOB->BSRR = SERVO_YAW_Pin |
                      SERVO_PITCH_Pin;
    }

    /* End yaw pulse */
    if (servo_counter == yaw_active_ticks)
    {
        GPIOB->BSRR =
            (uint32_t)SERVO_YAW_Pin << 16;
    }

    /* End pitch pulse */
    if (servo_counter == pitch_active_ticks)
    {
        GPIOB->BSRR =
            (uint32_t)SERVO_PITCH_Pin << 16;
    }

    /* Update frame counter */
    servo_counter++;

    if (servo_counter >= SERVO_PERIOD_TICKS)
    {
        servo_counter = 0;
    }
}
