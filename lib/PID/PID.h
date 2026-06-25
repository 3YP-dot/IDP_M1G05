#ifndef PID_H
#define PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    PID_MODE_MANUAL = 0,
    PID_MODE_AUTO   = 1
} PID_Mode;

typedef struct
{
    float kp;
    float ki;
    float kd;

    float dt;
    float tau;

    float out_min;
    float out_max;

    float integrator;
    float differentiator;

    float prev_error;
    float prev_measurement;

    float output;

    PID_Mode mode;
    uint8_t initialized;

} PID_Controller;

void PID_Init(PID_Controller *pid,
              float kp,
              float ki,
              float kd,
              float dt,
              float tau,
              float out_min,
              float out_max);

void PID_Reset(PID_Controller *pid);

void PID_SetTunings(PID_Controller *pid,
                    float kp,
                    float ki,
                    float kd);

void PID_SetOutputLimits(PID_Controller *pid,
                         float out_min,
                         float out_max);

void PID_SetMode(PID_Controller *pid,
                 PID_Mode mode,
                 float current_output);

float PID_Update(PID_Controller *pid,
                 float setpoint,
                 float measurement);

#ifdef __cplusplus
}
#endif

#endif