#include <Arduino.h>
#include "motor.h"

/*
    Motor A pins
*/
#define PWM_A       36
#define DIR2_A      37
#define DIR1_A      38

/*
    Motor B pins
*/
#define PWM_B       39
#define DIR1_B      40
#define DIR2_B      41

/*
    PWM settings
    Same style as your working code:
    5 kHz, 8-bit resolution
*/
#define MOTOR_PWM_FREQ_HZ   5000
#define MOTOR_PWM_RES_BITS  8

/*
    For Arduino ESP32 core v2, each PWM pin needs a channel.
    For Arduino ESP32 core v3, we can still assign channels safely.
*/
#define PWM_CHANNEL_A       0
#define PWM_CHANNEL_B       1

static float MotorPWM_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    return value;
}

static int MotorPWM_GetPwmPin(uint8_t motor)
{
    if (motor == MOTORA)
    {
        return PWM_A;
    }
    else if (motor == MOTORB)
    {
        return PWM_B;
    }

    return -1;
}

static int MotorPWM_GetDir1Pin(uint8_t motor)
{
    if (motor == MOTORA)
    {
        return DIR1_A;
    }
    else if (motor == MOTORB)
    {
        return DIR1_B;
    }

    return -1;
}

static int MotorPWM_GetDir2Pin(uint8_t motor)
{
    if (motor == MOTORA)
    {
        return DIR2_A;
    }
    else if (motor == MOTORB)
    {
        return DIR2_B;
    }

    return -1;
}

#if ESP_ARDUINO_VERSION_MAJOR < 3
static int MotorPWM_GetChannel(uint8_t motor)
{
    if (motor == MOTORA)
    {
        return PWM_CHANNEL_A;
    }
    else if (motor == MOTORB)
    {
        return PWM_CHANNEL_B;
    }

    return -1;
}
#endif

int MotorPWM_Init(void)
{
    /*
        Direction pins
    */
    pinMode(DIR1_A, OUTPUT);
    pinMode(DIR2_A, OUTPUT);

    pinMode(DIR1_B, OUTPUT);
    pinMode(DIR2_B, OUTPUT);

    digitalWrite(DIR1_A, LOW);
    digitalWrite(DIR2_A, LOW);

    digitalWrite(DIR1_B, LOW);
    digitalWrite(DIR2_B, LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    bool success_a = ledcAttachChannel(PWM_A,
                                       MOTOR_PWM_FREQ_HZ,
                                       MOTOR_PWM_RES_BITS,
                                       PWM_CHANNEL_A);

    bool success_b = ledcAttachChannel(PWM_B,
                                       MOTOR_PWM_FREQ_HZ,
                                       MOTOR_PWM_RES_BITS,
                                       PWM_CHANNEL_B);

    if (!success_a || !success_b)
    {
        return 0;
    }

#else

    ledcSetup(PWM_CHANNEL_A,
              MOTOR_PWM_FREQ_HZ,
              MOTOR_PWM_RES_BITS);

    ledcSetup(PWM_CHANNEL_B,
              MOTOR_PWM_FREQ_HZ,
              MOTOR_PWM_RES_BITS);

    ledcAttachPin(PWM_A, PWM_CHANNEL_A);
    ledcAttachPin(PWM_B, PWM_CHANNEL_B);

#endif

    MotorPWM_StopAll();

    return 1;
}

void MotorPWM_SetPercent(uint8_t motor, float percent)
{
    /*
        percent range:

        +100 = full forward
           0 = stop
        -100 = full reverse
    */

    int pwm_pin = MotorPWM_GetPwmPin(motor);
    int dir1_pin = MotorPWM_GetDir1Pin(motor);
    int dir2_pin = MotorPWM_GetDir2Pin(motor);

    if (pwm_pin < 0 || dir1_pin < 0 || dir2_pin < 0)
    {
        return;
    }

    percent = MotorPWM_Clamp(percent, -100.0f, 100.0f);

    if (percent > 0.0f)
    {
        digitalWrite(dir1_pin, HIGH);
        digitalWrite(dir2_pin, LOW);
    }
    else if (percent < 0.0f)
    {
        digitalWrite(dir1_pin, LOW);
        digitalWrite(dir2_pin, HIGH);

        percent = -percent;
    }
    else
    {
        digitalWrite(dir1_pin, LOW);
        digitalWrite(dir2_pin, LOW);
    }

    uint32_t duty_max = (1UL << MOTOR_PWM_RES_BITS) - 1UL;

    uint32_t duty =
        (uint32_t)((percent / 100.0f) * (float)duty_max);

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    ledcWrite(pwm_pin, duty);

#else

    int channel = MotorPWM_GetChannel(motor);

    if (channel >= 0)
    {
        ledcWrite(channel, duty);
    }

#endif
}

void MotorPWM_Stop(uint8_t motor)
{
    int pwm_pin = MotorPWM_GetPwmPin(motor);
    int dir1_pin = MotorPWM_GetDir1Pin(motor);
    int dir2_pin = MotorPWM_GetDir2Pin(motor);

    if (pwm_pin < 0 || dir1_pin < 0 || dir2_pin < 0)
    {
        return;
    }

    digitalWrite(dir1_pin, LOW);
    digitalWrite(dir2_pin, LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    ledcWrite(pwm_pin, 0);

#else

    int channel = MotorPWM_GetChannel(motor);

    if (channel >= 0)
    {
        ledcWrite(channel, 0);
    }

#endif
}

void MotorPWM_StopAll(void)
{
    MotorPWM_Stop(MOTORA);
    MotorPWM_Stop(MOTORB);
}