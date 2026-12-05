
#include "pid.h"

/* Initialize PID controller */
void PID_Init(PID_t *pid,
              float kp,
              float ki,
              float kd,
              float output_min,
              float output_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->output_min = output_min;
    pid->output_max = output_max;

    PID_Reset(pid);
}


/* Reset controller states */
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
    pid->output = 0.0f;
}



/* Calculate PID output */
float PID_Update(PID_t *pid,
                 float target,
                 float actual,
                 float dt)
{
    float error;
    float derivative;
    float new_integral;
    float new_output;

    /* Check pointer and sampling time */
    if (pid == 0 || dt <= 0.0f)
    {
        return 0.0f;
    }

    /* Calculate current error */
    error = target - actual;

    /* Calculate derivative */
    derivative = (error - pid->last_error) / dt;

    /* Calculate candidate integral */
    new_integral = pid->integral + error * dt;

    /* Calculate output with candidate integral */
    new_output = pid->kp * error
               + pid->ki * new_integral
               + pid->kd * derivative;

    /* Anti-windup: prevent integral accumulation
       when output is saturated in the same direction */
    if ((new_output > pid->output_max && error > 0.0f) ||
        (new_output < pid->output_min && error < 0.0f))
    {
        new_integral = pid->integral;

        new_output = pid->kp * error
                   + pid->ki * new_integral
                   + pid->kd * derivative;
    }

    /* Save integral state */
    pid->integral = new_integral;

    /* Limit output */
    if (new_output > pid->output_max)
    {
        new_output = pid->output_max;
    }
    else if (new_output < pid->output_min)
    {
        new_output = pid->output_min;
    }

    /* Update controller states */
    pid->last_error = error;
    pid->output = new_output;

    return pid->output;
}
