#include "SG90Servo.h"

SG90Servo::SG90Servo(uint8_t pin, int minUs, int maxUs)
    : _pin(pin), _minUs(minUs), _maxUs(maxUs), _attached(false)
{
}

bool SG90Servo::begin(int startAngle)
{
    _servo.setPeriodHertz(50);   // standard servo frequency
    int channel = _servo.attach(_pin, _minUs, _maxUs);

    _attached = (channel != 0);

    if (_attached) {
        writeAngle(startAngle);
    }

    return _attached;
}

void SG90Servo::writeAngle(int angle)
{
    if (!_attached) return;

    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    _servo.write(angle);
}

void SG90Servo::writeMicroseconds(int us)
{
    if (!_attached) return;

    if (us < _minUs) us = _minUs;
    if (us > _maxUs) us = _maxUs;

    _servo.writeMicroseconds(us);
}

void SG90Servo::center()
{
    writeMicroseconds(1500);
}

void SG90Servo::detach()
{
    if (_attached) {
        _servo.detach();
        _attached = false;
    }
}

bool SG90Servo::attached() const
{
    return _attached;
}