#ifndef CAMERA_SERVO_H
#define CAMERA_SERVO_H

#include <Arduino.h>

#define CAMERA_SERVO_HORIZONTAL_PIN 6
#define CAMERA_SERVO_VERTICAL_PIN   7

int CameraServo_Init(void);

void CameraServo_SetHorizontal(float angle);
void CameraServo_SetVertical(float angle);

#endif