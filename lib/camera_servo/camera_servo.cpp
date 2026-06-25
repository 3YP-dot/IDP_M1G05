#include <Arduino.h>
#include "camera_servo.h"

#define SERVO_HORIZONTAL_PIN CAMERA_SERVO_HORIZONTAL_PIN
#define SERVO_VERTICAL_PIN   CAMERA_SERVO_VERTICAL_PIN

#define SERVO_HORIZONTAL_CHANNEL 2
#define SERVO_VERTICAL_CHANNEL   3

#define SERVO_PWM_FREQ_HZ    50
#define SERVO_PWM_RES_BITS   16

#define SERVO_MIN_PULSE_US   500.0f
#define SERVO_MAX_PULSE_US   2500.0f
#define SERVO_PERIOD_US      20000.0f

static float Servo_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value) return max_value;
    if (value < min_value) return min_value;
    return value;
}

static uint32_t Servo_AngleToDuty(float angle)
{
    angle = Servo_Clamp(angle, 0.0f, 180.0f);

    float pulse_us =
        SERVO_MIN_PULSE_US +
        ((angle / 180.0f) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US));

    uint32_t duty_max = (1UL << SERVO_PWM_RES_BITS) - 1UL;

    uint32_t duty =
        (uint32_t)((pulse_us / SERVO_PERIOD_US) * (float)duty_max);

    return duty;
}

static void Servo_WriteAngle(uint8_t pin, uint8_t channel, float angle)
{
    uint32_t duty = Servo_AngleToDuty(angle);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}

int CameraServo_Init(void)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3

    bool ok_h = ledcAttachChannel(SERVO_HORIZONTAL_PIN,
                                  SERVO_PWM_FREQ_HZ,
                                  SERVO_PWM_RES_BITS,
                                  SERVO_HORIZONTAL_CHANNEL);

    bool ok_v = ledcAttachChannel(SERVO_VERTICAL_PIN,
                                  SERVO_PWM_FREQ_HZ,
                                  SERVO_PWM_RES_BITS,
                                  SERVO_VERTICAL_CHANNEL);

    if (!ok_h || !ok_v)
    {
        return 0;
    }

#else

    ledcSetup(SERVO_HORIZONTAL_CHANNEL,
              SERVO_PWM_FREQ_HZ,
              SERVO_PWM_RES_BITS);

    ledcSetup(SERVO_VERTICAL_CHANNEL,
              SERVO_PWM_FREQ_HZ,
              SERVO_PWM_RES_BITS);

    ledcAttachPin(SERVO_HORIZONTAL_PIN,
                  SERVO_HORIZONTAL_CHANNEL);

    ledcAttachPin(SERVO_VERTICAL_PIN,
                  SERVO_VERTICAL_CHANNEL);

#endif

    CameraServo_SetHorizontal(90.0f);
    CameraServo_SetVertical(90.0f);

    return 1;
}

void CameraServo_SetHorizontal(float angle)
{
    Servo_WriteAngle(SERVO_HORIZONTAL_PIN,
                     SERVO_HORIZONTAL_CHANNEL,
                     angle);
}

void CameraServo_SetVertical(float angle)
{
    Servo_WriteAngle(SERVO_VERTICAL_PIN,
                     SERVO_VERTICAL_CHANNEL,
                     angle);
}