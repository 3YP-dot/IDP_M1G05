#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "PID.h"

/* =========================
   Helper clamp function
   ========================= */

static float clamp(float value, float min, float max)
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

/* =========================
   Simulated DC Motor Model
   ========================= */

typedef struct
{
    float speed_rpm;
    float max_rpm;
    float time_constant;
} Motor_Model;

void Motor_Init(Motor_Model *motor)
{
    motor->speed_rpm = 0.0f;
    motor->max_rpm = 500.0f;
    motor->time_constant = 0.8f;
}

float Motor_Update(Motor_Model *motor,
                   float pwm_percent,
                   float load_disturbance,
                   float dt)
{
    /*
        Simple motor model:

        Higher PWM gives higher target speed.
        Load disturbance reduces actual speed.
    */

    float target_speed_from_pwm =
        (pwm_percent / 100.0f) * motor->max_rpm;

    float speed_error =
        target_speed_from_pwm - motor->speed_rpm;

    float acceleration =
        speed_error / motor->time_constant;

    motor->speed_rpm += acceleration * dt;

    motor->speed_rpm -= load_disturbance * dt;

    motor->speed_rpm =
        clamp(motor->speed_rpm, 0.0f, motor->max_rpm);

    return motor->speed_rpm;
}

/* =========================
   Sensor Noise
   ========================= */

float Add_Noise(float value, float noise_amplitude)
{
    float random_value =
        ((float)rand() / (float)RAND_MAX) * 2.0f - 1.0f;

    return value + random_value * noise_amplitude;
}

/* =========================
   Main Simulation
   ========================= */

int main(void)
{
    srand((unsigned int)time(NULL));

    PID_Controller speed_pid;
    Motor_Model motor;

    float dt = 0.01f;
    float total_time = 30.0f;

    float setpoint_rpm = 300.0f;
    float measured_rpm = 0.0f;
    float pwm_output = 0.0f;

    Motor_Init(&motor);

    PID_Init(&speed_pid,
             0.35f,     // Kp
             1.20f,     // Ki
             0.01f,     // Kd
             dt,        // sample time
             0.05f,     // derivative filter tau
             0.0f,      // min PWM
             100.0f);   // max PWM

    FILE *file = fopen("output.csv", "w");

    if (file == NULL)
    {
        printf("Failed to create output.csv\n");
        return 1;
    }

    fprintf(file, "time,setpoint_rpm,measured_rpm,pwm_output,load_disturbance\n");

    for (float time = 0.0f; time <= total_time; time += dt)
    {
        float load_disturbance = 0.0f;

        /*
            From 10s to 15s, simulate extra motor load.
        */
        if (time >= 10.0f && time <= 15.0f)
        {
            load_disturbance = 35.0f;
        }

        /*
            After 20s, change target speed from 300 RPM to 400 RPM.
        */
        if (time >= 20.0f)
        {
            setpoint_rpm = 400.0f;
        }

        measured_rpm =
            Add_Noise(motor.speed_rpm, 2.0f);

        pwm_output =
            PID_Update(&speed_pid,
                       setpoint_rpm,
                       measured_rpm);

        Motor_Update(&motor,
                     pwm_output,
                     load_disturbance,
                     dt);

        fprintf(file, "%.3f,%.3f,%.3f,%.3f,%.3f\n",
                time,
                setpoint_rpm,
                measured_rpm,
                pwm_output,
                load_disturbance);
    }

    fclose(file);

    printf("Simulation complete.\n");
    printf("CSV generated: output.csv\n");

    return 0;
}