#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

enum EncoderMotor
{
    ENCODER_MOTOR_A = 0,
    ENCODER_MOTOR_B = 1
};

typedef struct
{
    int32_t count;
    int32_t count_change;

    float counts_per_second;
    float rpm;

    /*
        Current signed wheel speed.
    */
    float wheel_speed_mps;

    /*
        Signed displacement from the reset position.
        Forward/reverse direction affects this value.
    */
    float displacement_m;

    /*
        Total wheel travel.
        This always increases, including when reversing.
    */
    float travel_distance_m;

} Encoder_Data_t;

int Encoder_Init(float counts_per_revolution,
                 float wheel_diameter_m);

int Encoder_Update(Encoder_Data_t *motor_a,
                   Encoder_Data_t *motor_b);

int32_t Encoder_GetCount(uint8_t motor);

void Encoder_Reset(uint8_t motor);
void Encoder_ResetAll(void);

void Encoder_SetDirection(uint8_t motor, int direction);

#endif