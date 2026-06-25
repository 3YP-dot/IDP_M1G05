#ifndef SG90_SERVO_H
#define SG90_SERVO_H

#include <Arduino.h>
#include <ESP32Servo.h>

class SG90Servo
{
public:
    SG90Servo(uint8_t pin, int minUs = 500, int maxUs = 2400);

    bool begin(int startAngle = 90);
    void writeAngle(int angle);
    void writeMicroseconds(int us);
    void center();
    void detach();
    bool attached() const;

private:
    Servo _servo;
    uint8_t _pin;
    int _minUs;
    int _maxUs;
    bool _attached;
};

#endif