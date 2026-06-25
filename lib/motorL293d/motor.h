#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

enum MotorID
{
    MOTORA = 0,
    MOTORB = 1
};

int MotorPWM_Init(void);

void MotorPWM_SetPercent(uint8_t motor, float percent);
void MotorPWM_Stop(uint8_t motor);
void MotorPWM_StopAll(void);

#endif