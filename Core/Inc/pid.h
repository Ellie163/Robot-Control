
#ifndef __PID_H
#define __PID_H

/* PID controller data structure */
typedef struct
{
    /* Controller gains */
    float kp;
    float ki;
    float kd;

    /* Controller states */
    float integral;
    float last_error;
    float output;

    /* Output limits */
    float output_min;
    float output_max;

} PID_t;


/* Initialize PID controller */
void PID_Init(PID_t *pid,
              float kp,
              float ki,
              float kd,
              float output_min,
              float output_max);

/* Calculate PID output */
float PID_Update(PID_t *pid,
                 float target,
                 float actual,
                 float dt);

/* Reset controller states */
void PID_Reset(PID_t *pid);

#endif
