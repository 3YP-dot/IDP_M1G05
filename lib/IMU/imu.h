#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

typedef struct
{
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;

    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;

    int16_t temp_raw;

    float accel_x_g;
    float accel_y_g;
    float accel_z_g;

    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float temp_c;

    float angle_x_deg;
    float angle_y_deg;
    float angle_z_deg;

} IMU_Data_t;

int IMU_Init(int sda_pin, int scl_pin);
int IMU_Read(IMU_Data_t *data);

void IMU_ResetAngle(void);
void IMU_SetAngle(float angle_x, float angle_y, float angle_z);

uint8_t IMU_GetAddress(void);

#endif