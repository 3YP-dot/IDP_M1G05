#include <Arduino.h>
#include <math.h>
#include "encoder.h"

/*
    Encoder pins
*/
#define MOTOR_A_ENCODER_A 18
#define MOTOR_A_ENCODER_B 8

#define MOTOR_B_ENCODER_A 16
#define MOTOR_B_ENCODER_B 17

#define ENCODER_DISTANCE_CALIBRATION 1.0f

/*
    Calculate speed every 100 ms.
*/
#define ENCODER_UPDATE_INTERVAL_US 100000UL

static volatile int32_t motor_a_count = 0;
static volatile int32_t motor_b_count = 0;

static portMUX_TYPE encoder_mux =
    portMUX_INITIALIZER_UNLOCKED;

static float counts_per_revolution = 1056.0f;
static float wheel_diameter_m = 0.065f;

static int motor_a_direction = 1;
static int motor_b_direction = 1;

static int32_t previous_motor_a_count = 0;
static int32_t previous_motor_b_count = 0;

static float motor_a_travel_distance_m = 0.0f;
static float motor_b_travel_distance_m = 0.0f;

static uint32_t previous_update_time_us = 0;

/*
    Motor A encoder interrupt.

    Channel A creates the interrupt.
    Channel B tells us the direction.
*/
static void IRAM_ATTR MotorA_EncoderISR()
{
    bool encoder_a = digitalRead(MOTOR_A_ENCODER_A);
    bool encoder_b = digitalRead(MOTOR_A_ENCODER_B);

    portENTER_CRITICAL_ISR(&encoder_mux);

    if (encoder_a == encoder_b)
    {
        motor_a_count++;
    }
    else
    {
        motor_a_count--;
    }

    portEXIT_CRITICAL_ISR(&encoder_mux);
}

/*
    Motor B encoder interrupt.
*/
static void IRAM_ATTR MotorB_EncoderISR()
{
    bool encoder_a = digitalRead(MOTOR_B_ENCODER_A);
    bool encoder_b = digitalRead(MOTOR_B_ENCODER_B);

    portENTER_CRITICAL_ISR(&encoder_mux);

    if (encoder_a == encoder_b)
    {
        motor_b_count++;
    }
    else
    {
        motor_b_count--;
    }

    portEXIT_CRITICAL_ISR(&encoder_mux);
}

int Encoder_Init(float new_counts_per_revolution,
                 float new_wheel_diameter_m)
{
    if (new_counts_per_revolution <= 0.0f)
    {
        return 0;
    }

    if (new_wheel_diameter_m <= 0.0f)
    {
        return 0;
    }

    counts_per_revolution =
        new_counts_per_revolution;

    wheel_diameter_m =
        new_wheel_diameter_m;

    pinMode(MOTOR_A_ENCODER_A, INPUT_PULLUP);
    pinMode(MOTOR_A_ENCODER_B, INPUT_PULLUP);

    pinMode(MOTOR_B_ENCODER_A, INPUT_PULLUP);
    pinMode(MOTOR_B_ENCODER_B, INPUT_PULLUP);

    Encoder_ResetAll();

    /*
        CHANGE counts both rising and falling edges.

        528 encoder lines × 2 edges = 1056 counts
        per output-shaft revolution.
    */
    attachInterrupt(
        digitalPinToInterrupt(MOTOR_A_ENCODER_A),
        MotorA_EncoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(MOTOR_B_ENCODER_A),
        MotorB_EncoderISR,
        CHANGE
    );

    previous_update_time_us = micros();

    return 1;
}

int Encoder_Update(Encoder_Data_t *motor_a,
                   Encoder_Data_t *motor_b)
{
    if (motor_a == NULL || motor_b == NULL)
    {
        return 0;
    }

    uint32_t current_time_us = micros();

    uint32_t elapsed_time_us =
        current_time_us - previous_update_time_us;

    if (elapsed_time_us < ENCODER_UPDATE_INTERVAL_US)
    {
        return 0;
    }

    int32_t raw_motor_a_count;
    int32_t raw_motor_b_count;

    /*
        Safely copy values used by the interrupts.
    */
    portENTER_CRITICAL(&encoder_mux);

    raw_motor_a_count = motor_a_count;
    raw_motor_b_count = motor_b_count;

    portEXIT_CRITICAL(&encoder_mux);

    int32_t current_motor_a_count =
        raw_motor_a_count * motor_a_direction;

    int32_t current_motor_b_count =
        raw_motor_b_count * motor_b_direction;

    int32_t motor_a_change =
        current_motor_a_count -
        previous_motor_a_count;

    int32_t motor_b_change =
        current_motor_b_count -
        previous_motor_b_count;

    float elapsed_seconds =
        elapsed_time_us / 1000000.0f;

    float motor_a_cps =
        motor_a_change / elapsed_seconds;

    float motor_b_cps =
        motor_b_change / elapsed_seconds;

    float motor_a_rpm =
        (motor_a_cps / counts_per_revolution) *
        60.0f;

    float motor_b_rpm =
        (motor_b_cps / counts_per_revolution) *
        60.0f;

    float wheel_circumference_m =
        PI *
        wheel_diameter_m *
        ENCODER_DISTANCE_CALIBRATION;

    float motor_a_speed_mps =
        (motor_a_rpm / 60.0f) *
        wheel_circumference_m;

    float motor_b_speed_mps =
        (motor_b_rpm / 60.0f) *
        wheel_circumference_m;

    /*
        Signed displacement from zero.
    */
    float motor_a_displacement_m =
        ((float)current_motor_a_count /
         counts_per_revolution) *
        wheel_circumference_m;

    float motor_b_displacement_m =
        ((float)current_motor_b_count /
         counts_per_revolution) *
        wheel_circumference_m;

    /*
        Add absolute movement so travel distance never
        decreases when the wheel reverses.
    */
    motor_a_travel_distance_m +=
        ((float)abs(motor_a_change) /
         counts_per_revolution) *
        wheel_circumference_m;

    motor_b_travel_distance_m +=
        ((float)abs(motor_b_change) /
         counts_per_revolution) *
        wheel_circumference_m;

    motor_a->count =
        current_motor_a_count;

    motor_a->count_change =
        motor_a_change;

    motor_a->counts_per_second =
        motor_a_cps;

    motor_a->rpm =
        motor_a_rpm;

    motor_a->wheel_speed_mps =
        motor_a_speed_mps;

    motor_a->displacement_m =
        motor_a_displacement_m;

    motor_a->travel_distance_m =
        motor_a_travel_distance_m;

    motor_b->count =
        current_motor_b_count;

    motor_b->count_change =
        motor_b_change;

    motor_b->counts_per_second =
        motor_b_cps;

    motor_b->rpm =
        motor_b_rpm;

    motor_b->wheel_speed_mps =
        motor_b_speed_mps;

    motor_b->displacement_m =
        motor_b_displacement_m;

    motor_b->travel_distance_m =
        motor_b_travel_distance_m;

    previous_motor_a_count =
        current_motor_a_count;

    previous_motor_b_count =
        current_motor_b_count;

    previous_update_time_us =
        current_time_us;

    return 1;
}

int32_t Encoder_GetCount(uint8_t motor)
{
    int32_t count = 0;

    portENTER_CRITICAL(&encoder_mux);

    if (motor == ENCODER_MOTOR_A)
    {
        count = motor_a_count;
    }
    else if (motor == ENCODER_MOTOR_B)
    {
        count = motor_b_count;
    }

    portEXIT_CRITICAL(&encoder_mux);

    if (motor == ENCODER_MOTOR_A)
    {
        count *= motor_a_direction;
    }
    else if (motor == ENCODER_MOTOR_B)
    {
        count *= motor_b_direction;
    }

    return count;
}

void Encoder_Reset(uint8_t motor)
{
    portENTER_CRITICAL(&encoder_mux);

    if (motor == ENCODER_MOTOR_A)
    {
        motor_a_count = 0;
    }
    else if (motor == ENCODER_MOTOR_B)
    {
        motor_b_count = 0;
    }

    portEXIT_CRITICAL(&encoder_mux);

    if (motor == ENCODER_MOTOR_A)
    {
        previous_motor_a_count = 0;
        motor_a_travel_distance_m = 0.0f;
    }
    else if (motor == ENCODER_MOTOR_B)
    {
        previous_motor_b_count = 0;
        motor_b_travel_distance_m = 0.0f;
    }
}

void Encoder_ResetAll(void)
{
    portENTER_CRITICAL(&encoder_mux);

    motor_a_count = 0;
    motor_b_count = 0;

    portEXIT_CRITICAL(&encoder_mux);

    previous_motor_a_count = 0;
    previous_motor_b_count = 0;

    motor_a_travel_distance_m = 0.0f;
    motor_b_travel_distance_m = 0.0f;

    previous_update_time_us = micros();
}

void Encoder_SetDirection(uint8_t motor,
                          int direction)
{
    direction = direction >= 0 ? 1 : -1;

    if (motor == ENCODER_MOTOR_A)
    {
        motor_a_direction = direction;
    }
    else if (motor == ENCODER_MOTOR_B)
    {
        motor_b_direction = direction;
    }
}