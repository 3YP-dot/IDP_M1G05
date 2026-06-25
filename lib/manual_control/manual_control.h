#ifndef MANUAL_CONTROL_H
#define MANUAL_CONTROL_H

#include <Arduino.h>

int ManualControl_Init(const char *wifi_name,
                       const char *wifi_password,
                       int imu_sda_pin,
                       int imu_scl_pin);

void ManualControl_SetDriveSpeed(float speed_percent);
void ManualControl_SetTurnSpeed(float speed_percent);

void ManualControl_Stop(void);
void ManualControl_ResetDistance(void);

String ManualControl_GetCurrentCommand(void);

#endif