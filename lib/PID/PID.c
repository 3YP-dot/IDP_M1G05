#include "PID.h"

static float PID_Clamp(float value, float min, float max)
{
    if (value > max)
    {
        return max;
    }

    if (value < min)
    {
        return min;
    }

    return value;
}

void PID_Init(PID_Controller *pid,
              float kp,
              float ki,
              float kd,
              float dt,
              float tau,
              float out_min,
              float out_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->dt = dt;
    pid->tau = tau;

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->integrator = 0.0f;
    pid->differentiator = 0.0f;

    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;

    pid->output = 0.0f;

    pid->mode = PID_MODE_AUTO;
    pid->initialized = 0;
}

void PID_Reset(PID_Controller *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integrator = 0.0f;
    pid->differentiator = 0.0f;

    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;

    pid->output = 0.0f;
    pid->initialized = 0;
}

void PID_SetTunings(PID_Controller *pid,
                    float kp,
                    float ki,
                    float kd)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetOutputLimits(PID_Controller *pid,
                         float out_min,
                         float out_max)
{
    if (pid == 0)
    {
        return;
    }

    if (out_min >= out_max)
    {
        return;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->output = PID_Clamp(pid->output, pid->out_min, pid->out_max);
    pid->integrator = PID_Clamp(pid->integrator, pid->out_min, pid->out_max);
}

void PID_SetMode(PID_Controller *pid,
                 PID_Mode mode,
                 float current_output)
{
    if (pid == 0)
    {
        return;
    }

    if (mode == PID_MODE_AUTO && pid->mode == PID_MODE_MANUAL)
    {
        pid->output = PID_Clamp(current_output, pid->out_min, pid->out_max);
        pid->integrator = pid->output;
        pid->initialized = 0;
    }

    pid->mode = mode;
}

float PID_Update(PID_Controller *pid,
                 float setpoint,
                 float measurement)
{
    if (pid == 0)
    {
        return 0.0f;
    }

    if (pid->mode == PID_MODE_MANUAL)
    {
        return pid->output;
    }

    if (pid->dt <= 0.0f)
    {
        return pid->output;
    }

    float error = setpoint - measurement;

    if (!pid->initialized)
    {
        pid->prev_error = error;
        pid->prev_measurement = measurement;
        pid->differentiator = 0.0f;
        pid->initialized = 1;
    }

    float proportional = pid->kp * error;

    float integrator_candidate =
        pid->integrator +
        0.5f * pid->ki * pid->dt * (error + pid->prev_error);

    float measurement_rate =
        (measurement - pid->prev_measurement) / pid->dt;

    float alpha = pid->tau / (pid->tau + pid->dt);

    pid->differentiator =
        alpha * pid->differentiator -
        (1.0f - alpha) * measurement_rate;

    float derivative = pid->kd * pid->differentiator;

    float output_unsaturated =
        proportional + integrator_candidate + derivative;

    float output_saturated =
        PID_Clamp(output_unsaturated, pid->out_min, pid->out_max);

    uint8_t output_too_high = output_unsaturated > pid->out_max;
    uint8_t output_too_low  = output_unsaturated < pid->out_min;

    if ((!output_too_high && !output_too_low) ||
        (output_too_high && error < 0.0f) ||
        (output_too_low  && error > 0.0f))
    {
        pid->integrator = integrator_candidate;
    }

    pid->output =
        proportional + pid->integrator + derivative;

    pid->output =
        PID_Clamp(pid->output, pid->out_min, pid->out_max);

    pid->prev_error = error;
    pid->prev_measurement = measurement;

    return pid->output;
}