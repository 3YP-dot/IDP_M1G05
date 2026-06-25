/*
    imu.cpp
    =======

    Drop-in MPU9250 IMU implementation for the SAR robot project.

    Wi-Fi-compatible revision based on the old working startup sequence.

    Project API:
        int IMU_Init(int sda_pin, int scl_pin);
        int IMU_Read(IMU_Data_t *data);
        void IMU_ResetAngle(void);
        void IMU_SetAngle(float angle_x,
                          float angle_y,
                          float angle_z);
        uint8_t IMU_GetAddress(void);

    Main stability improvements:
        - Gyro calibration at +/-250 dps
        - 20 Hz digital low-pass filter
        - Normal operation at +/-1000 dps
        - Microsecond integration timing
        - Calibration motion detection
        - Gyro deadband
        - Low-pass filtered angular velocity
        - Gravity-axis planar yaw for lift/tilt rejection
        - Slow stationary bias adaptation
        - No automatic reset at +/-360 degrees
        - FreeRTOS mutex protection

    The calibration approach and register-setting strategy are adapted
    from the MIT-licensed MPU9250 implementation by Brian R. Taylor,
    Bolder Flight Systems, 2017.

    Copyright (c) 2017 Bolder Flight Systems

    Permission is hereby granted, free of charge, to any person obtaining
    a copy of this software and associated documentation files (the
    "Software"), to deal in the Software without restriction, including
    without limitation the rights to use, copy, modify, merge, publish,
    distribute, sublicense, and/or sell copies of the Software, and to
    permit persons to whom the Software is furnished to do so, subject
    to the following conditions:

    The above copyright notice and this permission notice shall be
    included in all copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
    EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
    MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
    NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS
    BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
    ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
    CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "imu.h"

// ============================================================
// MPU9250 addresses
// ============================================================

#define MPU9250_ADDRESS_1                 0x68
#define MPU9250_ADDRESS_2                 0x69

// ============================================================
// MPU9250 registers
// ============================================================

#define MPU9250_SMPLRT_DIV                0x19
#define MPU9250_CONFIG                    0x1A
#define MPU9250_GYRO_CONFIG               0x1B
#define MPU9250_ACCEL_CONFIG              0x1C
#define MPU9250_ACCEL_CONFIG_2            0x1D

#define MPU9250_ACCEL_XOUT_H              0x3B

#define MPU9250_PWR_MGMT_1                0x6B
#define MPU9250_PWR_MGMT_2                0x6C

#define MPU9250_WHO_AM_I                  0x75

// ============================================================
// Expected WHO_AM_I values
// ============================================================

#define MPU9250_WHO_AM_I_VALUE            0x71
#define MPU9255_WHO_AM_I_VALUE            0x73
#define MPU6500_WHO_AM_I_VALUE            0x70

// ============================================================
// Power and clock values
// ============================================================

#define MPU9250_DEVICE_RESET              0x80
#define MPU9250_CLOCK_PLL                 0x01
#define MPU9250_ENABLE_ALL_SENSORS        0x00

// ============================================================
// Accelerometer settings
// ============================================================

/*
    +/-2 g
*/
#define MPU9250_ACCEL_RANGE_2G            0x00
#define MPU9250_ACCEL_SENSITIVITY       16384.0f

/*
    Accelerometer DLPF:
        0x04 = approximately 20 Hz
*/
#define MPU9250_ACCEL_DLPF_20HZ           0x04

// ============================================================
// Gyroscope settings
// ============================================================

/*
    Calibration range:
        +/-250 dps
        131 LSB per degree/second
*/
#define MPU9250_GYRO_RANGE_250DPS         0x00
#define MPU9250_GYRO_SENSITIVITY_250    131.0f

/*
    Optional wide operating range.

    The robot normally uses +/-250 dps for four-times better slow-turn
    resolution. These definitions are retained for compatibility.
*/
#define MPU9250_GYRO_RANGE_1000DPS        0x10
#define MPU9250_GYRO_SENSITIVITY_1000    32.8f

/*
    Gyroscope DLPF:
        0x04 = approximately 20 Hz
*/
#define MPU9250_GYRO_DLPF_20HZ            0x04

/*
    Sample rates:
        Internal gyro rate with DLPF = 1000 Hz

        Divider 19:
            1000 / (1 + 19) = 50 Hz

        Divider 9:
            1000 / (1 + 9) = 100 Hz
*/
#define MPU9250_CALIBRATION_DIVIDER       19
#define MPU9250_NORMAL_DIVIDER             9

// ============================================================
// I2C settings
// ============================================================

#define IMU_I2C_CLOCK_HZ              100000UL
#define IMU_I2C_TIMEOUT_MS                 20UL

// ============================================================
// Calibration settings
// ============================================================

/*
    Wait for temperature and sensor output to settle before calibration.
*/
#define IMU_STARTUP_SETTLE_MS            1500UL

/*
    500 samples at 50 Hz = approximately 10 seconds.

    Keep the robot completely still and keep motors stopped.
*/
#define IMU_CALIBRATION_SAMPLES            600
#define IMU_CALIBRATION_SAMPLE_DELAY_MS      5UL

/*
    Reject calibration when the robot was moved.

    A stationary MPU9250 should normally have a much smaller standard
    deviation than this.
*/
#define IMU_MAX_CALIBRATION_STDDEV_DPS      1.00f

/*
    Accept accelerometer magnitude near 1 g during calibration.
*/
#define IMU_MIN_STATIONARY_ACCEL_G          0.80f
#define IMU_MAX_STATIONARY_ACCEL_G          1.20f

/*
    Require at least 80 percent valid samples.
*/
#define IMU_MIN_VALID_CALIBRATION_SAMPLES  \
    ((IMU_CALIBRATION_SAMPLES * 80) / 100)

// ============================================================
// Runtime drift-control settings
// ============================================================

/*
    Corrected gyro values smaller than this are treated as zero.

    The robot's real turning speed is much larger than this value.
*/
#define IMU_GYRO_DEADBAND_DPS               0.12f

/*
    Low-pass filter:
        filtered =
            old * (1 - alpha)
            + new * alpha

    Smaller alpha gives stronger smoothing.
*/
#define IMU_GYRO_FILTER_ALPHA                0.50f

/*
    Ignore a delayed sample rather than integrating one very large jump.
*/
#define IMU_MAX_VALID_DT_SECONDS             0.100f

/*
    Very slow automatic bias correction while the sensor appears still.

    This compensates temperature-related bias drift after startup.
*/
#define IMU_ENABLE_STATIONARY_BIAS_UPDATE       1
#define IMU_STATIONARY_GYRO_LIMIT_DPS         0.60f
#define IMU_STATIONARY_ACCEL_MIN_G            0.92f
#define IMU_STATIONARY_ACCEL_MAX_G            1.08f
#define IMU_STATIONARY_CONFIRM_MS            2000UL
#define IMU_BIAS_UPDATE_ALPHA                  0.0005f

// ============================================================
// Planar yaw / lift rejection
// ============================================================

/*
    Estimate the gravity direction from the accelerometer and project the
    3-axis gyro vector onto that direction. This measures rotation around
    the world's vertical axis instead of blindly integrating local gyro Z.
*/
#define IMU_GRAVITY_FILTER_ALPHA               0.15f
#define IMU_GRAVITY_UPDATE_MIN_G               0.75f
#define IMU_GRAVITY_UPDATE_MAX_G               1.25f

/*
    Freeze planar yaw while the robot is strongly accelerating or tilted
    beyond approximately 35 degrees. A floor-turning robot should remain
    close to level; lifting and tilting must not become a large turn angle.
*/
#define IMU_PLANAR_VALID_MIN_G                 0.65f
#define IMU_PLANAR_VALID_MAX_G                 1.35f
#define IMU_PLANAR_MIN_VERTICAL_COS            0.8192f

/*
    Final physical-angle calibration factor.
    Start at 1.0 and tune only after the stationary reading is stable.
*/
#define IMU_YAW_SCALE                          1.0000f

// ============================================================
// Debug
// ============================================================

/*
    Set to 1 while diagnosing drift.
    Set to 0 after the IMU is confirmed stable.
*/
#define IMU_DEBUG_ENABLED                        0
#define IMU_DEBUG_INTERVAL_MS                  500UL

// ============================================================
// Internal state
// ============================================================

static uint8_t imu_address =
    MPU9250_ADDRESS_1;

static float gyro_sensitivity =
    MPU9250_GYRO_SENSITIVITY_1000;

static float gyro_bias_x_dps = 0.0f;
static float gyro_bias_y_dps = 0.0f;
static float gyro_bias_z_dps = 0.0f;

static float filtered_gyro_x_dps = 0.0f;
static float filtered_gyro_y_dps = 0.0f;
static float filtered_sensor_gyro_z_dps = 0.0f;

/*
    This Z value is the planar yaw rate used by motion control.
*/
static float filtered_gyro_z_dps = 0.0f;

static float gravity_x_unit = 0.0f;
static float gravity_y_unit = 0.0f;
static float gravity_z_unit = 1.0f;
static float gravity_axis_sign = 1.0f;
static int gravity_initialized = 0;

static float previous_gyro_x_dps = 0.0f;
static float previous_gyro_y_dps = 0.0f;
static float previous_gyro_z_dps = 0.0f;

static float angle_x_deg = 0.0f;
static float angle_y_deg = 0.0f;
static float angle_z_deg = 0.0f;

static uint32_t last_read_time_us = 0;

static unsigned long stationary_start_ms = 0;

static SemaphoreHandle_t imu_mutex = NULL;

// ============================================================
// Lock helpers
// ============================================================

static int IMU_Lock(TickType_t timeout_ticks)
{
    if (imu_mutex == NULL)
    {
        return 1;
    }

    return xSemaphoreTake(
        imu_mutex,
        timeout_ticks
    ) == pdTRUE;
}

static void IMU_Unlock(void)
{
    if (imu_mutex != NULL)
    {
        xSemaphoreGive(
            imu_mutex
        );
    }
}

// ============================================================
// I2C register helpers
// ============================================================

static int IMU_ReadRegister(
    uint8_t reg,
    uint8_t *value);

static int IMU_WriteRegister(
    uint8_t reg,
    uint8_t value)
{
    Wire.beginTransmission(
        imu_address
    );

    Wire.write(reg);
    Wire.write(value);

    if (Wire.endTransmission() != 0)
    {
        return 0;
    }

    delay(2);

    /*
        Readback is diagnostic only.

        The user's older IMU implementation did not reject startup just
        because a configuration readback was delayed or contained a
        reserved bit. Returning success after a valid I2C write prevents
        IMU_Init() from blocking the Wi-Fi startup unnecessarily.
    */
    uint8_t readback = 0xFF;

    if (IMU_ReadRegister(
            reg,
            &readback))
    {
        if (readback != value)
        {
            Serial.print(
                "IMU register warning 0x"
            );

            Serial.print(
                reg,
                HEX
            );

            Serial.print(
                ": wrote 0x"
            );

            Serial.print(
                value,
                HEX
            );

            Serial.print(
                ", read 0x"
            );

            Serial.println(
                readback,
                HEX
            );
        }
    }

    return 1;
}

static int IMU_WriteRegisterNoVerify(
    uint8_t reg,
    uint8_t value)
{
    Wire.beginTransmission(
        imu_address
    );

    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

static int IMU_ReadRegister(
    uint8_t reg,
    uint8_t *value)
{
    if (value == NULL)
    {
        return 0;
    }

    Wire.beginTransmission(
        imu_address
    );

    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
    {
        return 0;
    }

    uint8_t requested =
        Wire.requestFrom(
            imu_address,
            (uint8_t)1
        );

    if (requested != 1 ||
        Wire.available() < 1)
    {
        return 0;
    }

    *value = Wire.read();

    return 1;
}

static int16_t IMU_ReadInt16FromWire(void)
{
    uint8_t high_byte =
        Wire.read();

    uint8_t low_byte =
        Wire.read();

    return (int16_t)(
        ((uint16_t)high_byte << 8) |
        (uint16_t)low_byte
    );
}

// ============================================================
// Address detection
// ============================================================

static int IMU_CheckAddress(
    uint8_t address)
{
    imu_address = address;

    uint8_t who_am_i = 0xFF;

    if (!IMU_ReadRegister(
            MPU9250_WHO_AM_I,
            &who_am_i))
    {
        return 0;
    }

    Serial.print(
        "MPU WHO_AM_I at 0x"
    );

    Serial.print(
        address,
        HEX
    );

    Serial.print(
        " = 0x"
    );

    Serial.println(
        who_am_i,
        HEX
    );

    if (who_am_i ==
            MPU9250_WHO_AM_I_VALUE ||
        who_am_i ==
            MPU9255_WHO_AM_I_VALUE ||
        who_am_i ==
            MPU6500_WHO_AM_I_VALUE)
    {
        return 1;
    }

    return 0;
}

// ============================================================
// Raw sample reading
// ============================================================

typedef struct
{
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;

    int16_t temp_raw;

    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
} IMU_RawSample;

static int IMU_ReadRawSample(
    IMU_RawSample *sample)
{
    if (sample == NULL)
    {
        return 0;
    }

    Wire.beginTransmission(
        imu_address
    );

    Wire.write(
        MPU9250_ACCEL_XOUT_H
    );

    if (Wire.endTransmission(false) != 0)
    {
        return 0;
    }

    uint8_t requested =
        Wire.requestFrom(
            imu_address,
            (uint8_t)14
        );

    if (requested != 14 ||
        Wire.available() < 14)
    {
        return 0;
    }

    sample->accel_x_raw =
        IMU_ReadInt16FromWire();

    sample->accel_y_raw =
        IMU_ReadInt16FromWire();

    sample->accel_z_raw =
        IMU_ReadInt16FromWire();

    sample->temp_raw =
        IMU_ReadInt16FromWire();

    sample->gyro_x_raw =
        IMU_ReadInt16FromWire();

    sample->gyro_y_raw =
        IMU_ReadInt16FromWire();

    sample->gyro_z_raw =
        IMU_ReadInt16FromWire();

    return 1;
}

// ============================================================
// Sensor configuration
// ============================================================

static int IMU_ConfigureForCalibration(void)
{
    /*
        +/-250 dps gives the best bias resolution.
    */
    if (!IMU_WriteRegister(
            MPU9250_GYRO_CONFIG,
            MPU9250_GYRO_RANGE_250DPS))
    {
        return 0;
    }

    gyro_sensitivity =
        MPU9250_GYRO_SENSITIVITY_250;

    if (!IMU_WriteRegister(
            MPU9250_CONFIG,
            MPU9250_GYRO_DLPF_20HZ))
    {
        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_ACCEL_CONFIG_2,
            MPU9250_ACCEL_DLPF_20HZ))
    {
        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_SMPLRT_DIV,
            MPU9250_CALIBRATION_DIVIDER))
    {
        return 0;
    }

    return 1;
}

static int IMU_ConfigureForNormalOperation(void)
{
    /*
        +/-250 dps gives the robot four-times better resolution than the
        old +/-1000 dps setting. The SAR chassis turns far below 250 dps.
    */
    if (!IMU_WriteRegister(
            MPU9250_GYRO_CONFIG,
            MPU9250_GYRO_RANGE_250DPS))
    {
        return 0;
    }

    gyro_sensitivity =
        MPU9250_GYRO_SENSITIVITY_250;

    if (!IMU_WriteRegister(
            MPU9250_CONFIG,
            MPU9250_GYRO_DLPF_20HZ))
    {
        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_ACCEL_CONFIG_2,
            MPU9250_ACCEL_DLPF_20HZ))
    {
        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_SMPLRT_DIV,
            MPU9250_NORMAL_DIVIDER))
    {
        return 0;
    }

    return 1;
}

// ============================================================
// Gyro calibration
// ============================================================

typedef struct
{
    double mean;
    double m2;
    uint32_t count;
} RunningStatistics;

static void Statistics_Reset(
    RunningStatistics *statistics)
{
    statistics->mean = 0.0;
    statistics->m2 = 0.0;
    statistics->count = 0;
}

static void Statistics_Add(
    RunningStatistics *statistics,
    double value)
{
    statistics->count++;

    double delta =
        value -
        statistics->mean;

    statistics->mean +=
        delta /
        statistics->count;

    double delta_2 =
        value -
        statistics->mean;

    statistics->m2 +=
        delta *
        delta_2;
}

static double Statistics_StandardDeviation(
    const RunningStatistics *statistics)
{
    if (statistics->count < 2)
    {
        return 0.0;
    }

    return sqrt(
        statistics->m2 /
        (statistics->count - 1)
    );
}

static int IMU_CalibrateGyro(void)
{
    if (!IMU_ConfigureForCalibration())
    {
        Serial.println(
            "IMU calibration configuration failed."
        );

        return 0;
    }

    Serial.println();
    Serial.println(
        "Gyro calibration starting."
    );

    Serial.println(
        "Keep the robot completely still."
    );

    Serial.println(
        "Keep all motors stopped."
    );

    RunningStatistics statistics_x;
    RunningStatistics statistics_y;
    RunningStatistics statistics_z;

    Statistics_Reset(
        &statistics_x
    );

    Statistics_Reset(
        &statistics_y
    );

    Statistics_Reset(
        &statistics_z
    );

    uint32_t valid_samples = 0;

    for (uint32_t index = 0;
         index < IMU_CALIBRATION_SAMPLES;
         index++)
    {
        IMU_RawSample sample;

        if (IMU_ReadRawSample(
                &sample))
        {
            float accel_x_g =
                sample.accel_x_raw /
                MPU9250_ACCEL_SENSITIVITY;

            float accel_y_g =
                sample.accel_y_raw /
                MPU9250_ACCEL_SENSITIVITY;

            float accel_z_g =
                sample.accel_z_raw /
                MPU9250_ACCEL_SENSITIVITY;

            float accel_magnitude_g =
                sqrtf(
                    accel_x_g * accel_x_g +
                    accel_y_g * accel_y_g +
                    accel_z_g * accel_z_g
                );

            /*
                Use every successfully read gyro sample.

                The accelerometer magnitude is not used as a hard reject
                here because some MPU9250 modules have enough accel
                offset to fail a strict 0.8g-1.2g gate even while still.
            */
            (void)accel_magnitude_g;

            float gyro_x_dps =
                sample.gyro_x_raw /
                gyro_sensitivity;

            float gyro_y_dps =
                sample.gyro_y_raw /
                gyro_sensitivity;

            float gyro_z_dps =
                sample.gyro_z_raw /
                gyro_sensitivity;

            Statistics_Add(
                &statistics_x,
                gyro_x_dps
            );

            Statistics_Add(
                &statistics_y,
                gyro_y_dps
            );

            Statistics_Add(
                &statistics_z,
                gyro_z_dps
            );

            valid_samples++;
        }

        delay(
            IMU_CALIBRATION_SAMPLE_DELAY_MS
        );
    }

    if (valid_samples <
        IMU_MIN_VALID_CALIBRATION_SAMPLES)
    {
        Serial.print(
            "Gyro calibration failed. Valid samples: "
        );

        Serial.println(
            valid_samples
        );

        return 0;
    }

    float stddev_x =
        (float)Statistics_StandardDeviation(
            &statistics_x
        );

    float stddev_y =
        (float)Statistics_StandardDeviation(
            &statistics_y
        );

    float stddev_z =
        (float)Statistics_StandardDeviation(
            &statistics_z
        );

    Serial.print(
        "Gyro calibration standard deviation X/Y/Z: "
    );

    Serial.print(
        stddev_x,
        4
    );

    Serial.print(" / ");

    Serial.print(
        stddev_y,
        4
    );

    Serial.print(" / ");

    Serial.println(
        stddev_z,
        4
    );

    if (stddev_x >
            IMU_MAX_CALIBRATION_STDDEV_DPS ||
        stddev_y >
            IMU_MAX_CALIBRATION_STDDEV_DPS ||
        stddev_z >
            IMU_MAX_CALIBRATION_STDDEV_DPS)
    {
        Serial.println(
            "Gyro calibration rejected: the robot moved or vibrated."
        );

        return 0;
    }

    gyro_bias_x_dps =
        (float)statistics_x.mean;

    gyro_bias_y_dps =
        (float)statistics_y.mean;

    gyro_bias_z_dps =
        (float)statistics_z.mean;

    if (fabsf(gyro_bias_x_dps) > 8.0f ||
        fabsf(gyro_bias_y_dps) > 8.0f ||
        fabsf(gyro_bias_z_dps) > 8.0f)
    {
        Serial.println(
            "Gyro calibration rejected: abnormal gyro bias."
        );

        return 0;
    }

    Serial.print(
        "Gyro bias X/Y/Z dps: "
    );

    Serial.print(
        gyro_bias_x_dps,
        6
    );

    Serial.print(" / ");

    Serial.print(
        gyro_bias_y_dps,
        6
    );

    Serial.print(" / ");

    Serial.println(
        gyro_bias_z_dps,
        6
    );

    if (!IMU_ConfigureForNormalOperation())
    {
        Serial.println(
            "Unable to restore normal IMU configuration."
        );

        return 0;
    }

    delay(100);

    return 1;
}

// ============================================================
// Filtering and drift helpers
// ============================================================

static float IMU_ApplyDeadband(
    float value)
{
    if (fabsf(value) <
        IMU_GYRO_DEADBAND_DPS)
    {
        return 0.0f;
    }

    return value;
}

static float IMU_LowPass(
    float previous,
    float input)
{
    return previous *
               (1.0f -
                IMU_GYRO_FILTER_ALPHA) +
           input *
               IMU_GYRO_FILTER_ALPHA;
}

static void IMU_UpdateGravityDirection(
    float accel_x_g,
    float accel_y_g,
    float accel_z_g,
    float accel_magnitude_g)
{
    if (accel_magnitude_g <
            IMU_GRAVITY_UPDATE_MIN_G ||
        accel_magnitude_g >
            IMU_GRAVITY_UPDATE_MAX_G ||
        accel_magnitude_g <= 0.0f)
    {
        return;
    }

    float measured_x =
        accel_x_g /
        accel_magnitude_g;

    float measured_y =
        accel_y_g /
        accel_magnitude_g;

    float measured_z =
        accel_z_g /
        accel_magnitude_g;

    if (!gravity_initialized)
    {
        gravity_x_unit = measured_x;
        gravity_y_unit = measured_y;
        gravity_z_unit = measured_z;

        gravity_axis_sign =
            measured_z >= 0.0f
                ? 1.0f
                : -1.0f;

        gravity_initialized = 1;
        return;
    }

    gravity_x_unit =
        gravity_x_unit *
            (1.0f -
             IMU_GRAVITY_FILTER_ALPHA) +
        measured_x *
            IMU_GRAVITY_FILTER_ALPHA;

    gravity_y_unit =
        gravity_y_unit *
            (1.0f -
             IMU_GRAVITY_FILTER_ALPHA) +
        measured_y *
            IMU_GRAVITY_FILTER_ALPHA;

    gravity_z_unit =
        gravity_z_unit *
            (1.0f -
             IMU_GRAVITY_FILTER_ALPHA) +
        measured_z *
            IMU_GRAVITY_FILTER_ALPHA;

    float gravity_norm =
        sqrtf(
            gravity_x_unit *
                gravity_x_unit +
            gravity_y_unit *
                gravity_y_unit +
            gravity_z_unit *
                gravity_z_unit
        );

    if (gravity_norm > 0.0001f)
    {
        gravity_x_unit /= gravity_norm;
        gravity_y_unit /= gravity_norm;
        gravity_z_unit /= gravity_norm;
    }
}

static float IMU_CalculatePlanarYawRate(
    float gyro_x_dps,
    float gyro_y_dps,
    float sensor_gyro_z_dps,
    float accel_magnitude_g)
{
    if (!gravity_initialized)
    {
        return IMU_ApplyDeadband(
            sensor_gyro_z_dps
        ) * IMU_YAW_SCALE;
    }

    if (accel_magnitude_g <
            IMU_PLANAR_VALID_MIN_G ||
        accel_magnitude_g >
            IMU_PLANAR_VALID_MAX_G ||
        fabsf(gravity_z_unit) <
            IMU_PLANAR_MIN_VERTICAL_COS)
    {
        /*
            The robot is being lifted, strongly accelerated or tilted.
            Do not count that non-planar motion as a ground turn.
        */
        return 0.0f;
    }

    float projected_rate =
        gyro_x_dps *
            gravity_x_unit +
        gyro_y_dps *
            gravity_y_unit +
        sensor_gyro_z_dps *
            gravity_z_unit;

    projected_rate *=
        gravity_axis_sign *
        IMU_YAW_SCALE;

    return IMU_ApplyDeadband(
        projected_rate
    );
}

static int IMU_SensorAppearsStationary(
    float accel_magnitude_g,
    float raw_corrected_x_dps,
    float raw_corrected_y_dps,
    float raw_corrected_z_dps)
{
    if (accel_magnitude_g <
            IMU_STATIONARY_ACCEL_MIN_G ||
        accel_magnitude_g >
            IMU_STATIONARY_ACCEL_MAX_G)
    {
        return 0;
    }

    if (fabsf(raw_corrected_x_dps) >
            IMU_STATIONARY_GYRO_LIMIT_DPS ||
        fabsf(raw_corrected_y_dps) >
            IMU_STATIONARY_GYRO_LIMIT_DPS ||
        fabsf(raw_corrected_z_dps) >
            IMU_STATIONARY_GYRO_LIMIT_DPS)
    {
        return 0;
    }

    return 1;
}

static void IMU_UpdateStationaryBias(
    float raw_gyro_x_dps,
    float raw_gyro_y_dps,
    float raw_gyro_z_dps,
    float accel_magnitude_g)
{
#if IMU_ENABLE_STATIONARY_BIAS_UPDATE
    float corrected_x =
        raw_gyro_x_dps -
        gyro_bias_x_dps;

    float corrected_y =
        raw_gyro_y_dps -
        gyro_bias_y_dps;

    float corrected_z =
        raw_gyro_z_dps -
        gyro_bias_z_dps;

    if (IMU_SensorAppearsStationary(
            accel_magnitude_g,
            corrected_x,
            corrected_y,
            corrected_z))
    {
        if (stationary_start_ms == 0)
        {
            stationary_start_ms =
                millis();
        }

        if (millis() -
                stationary_start_ms >=
            IMU_STATIONARY_CONFIRM_MS)
        {
            gyro_bias_x_dps +=
                IMU_BIAS_UPDATE_ALPHA *
                corrected_x;

            gyro_bias_y_dps +=
                IMU_BIAS_UPDATE_ALPHA *
                corrected_y;

            gyro_bias_z_dps +=
                IMU_BIAS_UPDATE_ALPHA *
                corrected_z;
        }
    }
    else
    {
        stationary_start_ms = 0;
    }
#else
    (void)raw_gyro_x_dps;
    (void)raw_gyro_y_dps;
    (void)raw_gyro_z_dps;
    (void)accel_magnitude_g;
#endif
}

// ============================================================
// Public API
// ============================================================

int IMU_Init(
    int sda_pin,
    int scl_pin)
{
    if (imu_mutex == NULL)
    {
        imu_mutex =
            xSemaphoreCreateMutex();

        if (imu_mutex == NULL)
        {
            Serial.println(
                "Unable to create IMU mutex."
            );

            return 0;
        }
    }

    /*
        Match the old working IMU initialization.
    */
    pinMode(
        sda_pin,
        INPUT_PULLUP
    );

    pinMode(
        scl_pin,
        INPUT_PULLUP
    );

    Wire.begin(
        sda_pin,
        scl_pin
    );

    Wire.setClock(
        IMU_I2C_CLOCK_HZ
    );

#if defined(ESP32)
    Wire.setTimeOut(
        IMU_I2C_TIMEOUT_MS
    );
#endif

    delay(100);

    if (!IMU_CheckAddress(
            MPU9250_ADDRESS_1))
    {
        if (!IMU_CheckAddress(
                MPU9250_ADDRESS_2))
        {
            Serial.println(
                "MPU9250 not found at 0x68 or 0x69."
            );

            return 0;
        }
    }

    /*
        Reset device.
        Verification is not used for the reset register because the
        value clears itself.
    */
    if (!IMU_WriteRegisterNoVerify(
            MPU9250_PWR_MGMT_1,
            MPU9250_DEVICE_RESET))
    {
        Serial.println(
            "MPU9250 reset command failed."
        );

        return 0;
    }

    delay(100);

    if (!IMU_WriteRegister(
            MPU9250_PWR_MGMT_1,
            MPU9250_CLOCK_PLL))
    {
        Serial.println(
            "MPU9250 clock configuration failed."
        );

        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_PWR_MGMT_2,
            MPU9250_ENABLE_ALL_SENSORS))
    {
        Serial.println(
            "MPU9250 sensor enable failed."
        );

        return 0;
    }

    if (!IMU_WriteRegister(
            MPU9250_ACCEL_CONFIG,
            MPU9250_ACCEL_RANGE_2G))
    {
        Serial.println(
            "MPU9250 accelerometer range configuration failed."
        );

        return 0;
    }

    Serial.println(
        "Waiting for MPU9250 to stabilise..."
    );

    delay(
        IMU_STARTUP_SETTLE_MS
    );

    if (!IMU_CalibrateGyro())
    {
        Serial.println(
            "IMU gyro calibration failed."
        );

        return 0;
    }

    /*
        Clear all integration and filter history after calibration.
    */
    angle_x_deg = 0.0f;
    angle_y_deg = 0.0f;
    angle_z_deg = 0.0f;

    filtered_gyro_x_dps = 0.0f;
    filtered_gyro_y_dps = 0.0f;
    filtered_sensor_gyro_z_dps = 0.0f;
    filtered_gyro_z_dps = 0.0f;

    gravity_x_unit = 0.0f;
    gravity_y_unit = 0.0f;
    gravity_z_unit = 1.0f;
    gravity_axis_sign = 1.0f;
    gravity_initialized = 0;

    previous_gyro_x_dps = 0.0f;
    previous_gyro_y_dps = 0.0f;
    previous_gyro_z_dps = 0.0f;

    stationary_start_ms = 0;

    last_read_time_us =
        micros();

    uint8_t gyro_config_readback =
        0xFF;

    uint8_t config_readback =
        0xFF;

    uint8_t sample_divider_readback =
        0xFF;

    IMU_ReadRegister(
        MPU9250_GYRO_CONFIG,
        &gyro_config_readback
    );

    IMU_ReadRegister(
        MPU9250_CONFIG,
        &config_readback
    );

    IMU_ReadRegister(
        MPU9250_SMPLRT_DIV,
        &sample_divider_readback
    );

    Serial.print(
        "Normal GYRO_CONFIG = 0x"
    );

    Serial.println(
        gyro_config_readback,
        HEX
    );

    Serial.print(
        "Normal CONFIG = 0x"
    );

    Serial.println(
        config_readback,
        HEX
    );

    Serial.print(
        "Normal SMPLRT_DIV = "
    );

    Serial.println(
        sample_divider_readback
    );

    Serial.println(
        "IMU initialization complete."
    );

    return 1;
}

int IMU_Read(
    IMU_Data_t *data)
{
    if (data == NULL)
    {
        return 0;
    }

    if (!IMU_Lock(
            pdMS_TO_TICKS(
                IMU_I2C_TIMEOUT_MS
            )))
    {
        return 0;
    }

    IMU_RawSample sample;

    if (!IMU_ReadRawSample(
            &sample))
    {
        IMU_Unlock();
        return 0;
    }

    uint32_t now_us =
        micros();

    uint32_t elapsed_us =
        now_us -
        last_read_time_us;

    last_read_time_us =
        now_us;

    float dt_seconds =
        elapsed_us /
        1000000.0f;

    if (dt_seconds <= 0.0f ||
        dt_seconds >
            IMU_MAX_VALID_DT_SECONDS)
    {
        /*
            Ignore abnormal timing after blocking code or debugger pauses.
        */
        dt_seconds = 0.0f;
    }

    float accel_x_g =
        sample.accel_x_raw /
        MPU9250_ACCEL_SENSITIVITY;

    float accel_y_g =
        sample.accel_y_raw /
        MPU9250_ACCEL_SENSITIVITY;

    float accel_z_g =
        sample.accel_z_raw /
        MPU9250_ACCEL_SENSITIVITY;

    float accel_magnitude_g =
        sqrtf(
            accel_x_g * accel_x_g +
            accel_y_g * accel_y_g +
            accel_z_g * accel_z_g
        );

    IMU_UpdateGravityDirection(
        accel_x_g,
        accel_y_g,
        accel_z_g,
        accel_magnitude_g
    );

    float raw_gyro_x_dps =
        sample.gyro_x_raw /
        gyro_sensitivity;

    float raw_gyro_y_dps =
        sample.gyro_y_raw /
        gyro_sensitivity;

    float raw_gyro_z_dps =
        sample.gyro_z_raw /
        gyro_sensitivity;

    /*
        Slowly follow temperature-related bias changes only when the
        complete sensor appears stationary.
    */
    IMU_UpdateStationaryBias(
        raw_gyro_x_dps,
        raw_gyro_y_dps,
        raw_gyro_z_dps,
        accel_magnitude_g
    );

    float corrected_gyro_x_dps =
        raw_gyro_x_dps -
        gyro_bias_x_dps;

    float corrected_gyro_y_dps =
        raw_gyro_y_dps -
        gyro_bias_y_dps;

    float corrected_gyro_z_dps =
        raw_gyro_z_dps -
        gyro_bias_z_dps;

    corrected_gyro_x_dps =
        IMU_ApplyDeadband(
            corrected_gyro_x_dps
        );

    corrected_gyro_y_dps =
        IMU_ApplyDeadband(
            corrected_gyro_y_dps
        );

    filtered_gyro_x_dps =
        IMU_LowPass(
            filtered_gyro_x_dps,
            corrected_gyro_x_dps
        );

    filtered_gyro_y_dps =
        IMU_LowPass(
            filtered_gyro_y_dps,
            corrected_gyro_y_dps
        );

    filtered_sensor_gyro_z_dps =
        IMU_LowPass(
            filtered_sensor_gyro_z_dps,
            corrected_gyro_z_dps
        );

    filtered_gyro_z_dps =
        IMU_CalculatePlanarYawRate(
            filtered_gyro_x_dps,
            filtered_gyro_y_dps,
            filtered_sensor_gyro_z_dps,
            accel_magnitude_g
        );

    /*
        X and Y integrate the local filtered gyro values.
        Z integrates the lift-rejected gravity-axis yaw rate.
    */
    if (dt_seconds > 0.0f)
    {
        angle_x_deg +=
            0.5f *
            (
                previous_gyro_x_dps +
                filtered_gyro_x_dps
            ) *
            dt_seconds;

        angle_y_deg +=
            0.5f *
            (
                previous_gyro_y_dps +
                filtered_gyro_y_dps
            ) *
            dt_seconds;

        angle_z_deg +=
            0.5f *
            (
                previous_gyro_z_dps +
                filtered_gyro_z_dps
            ) *
            dt_seconds;
    }

    previous_gyro_x_dps =
        filtered_gyro_x_dps;

    previous_gyro_y_dps =
        filtered_gyro_y_dps;

    previous_gyro_z_dps =
        filtered_gyro_z_dps;

    /*
        Populate the existing project structure.
    */
    data->accel_x_raw =
        sample.accel_x_raw;

    data->accel_y_raw =
        sample.accel_y_raw;

    data->accel_z_raw =
        sample.accel_z_raw;

    data->temp_raw =
        sample.temp_raw;

    data->gyro_x_raw =
        sample.gyro_x_raw;

    data->gyro_y_raw =
        sample.gyro_y_raw;

    data->gyro_z_raw =
        sample.gyro_z_raw;

    data->accel_x_g =
        accel_x_g;

    data->accel_y_g =
        accel_y_g;

    data->accel_z_g =
        accel_z_g;

    /*
        X/Y are corrected local gyro values.
        Z is the corrected planar yaw rate used by motion control.
    */
    data->gyro_x_dps =
        filtered_gyro_x_dps;

    data->gyro_y_dps =
        filtered_gyro_y_dps;

    data->gyro_z_dps =
        filtered_gyro_z_dps;

    data->temp_c =
        (
            sample.temp_raw /
            333.87f
        ) +
        21.0f;

    data->angle_x_deg =
        angle_x_deg;

    data->angle_y_deg =
        angle_y_deg;

    data->angle_z_deg =
        angle_z_deg;

#if IMU_DEBUG_ENABLED
    static unsigned long last_debug_ms =
        0;

    if (millis() -
            last_debug_ms >=
        IMU_DEBUG_INTERVAL_MS)
    {
        last_debug_ms =
            millis();

        Serial.print(
            "IMU Z raw/bias/planar-yaw/angle: "
        );

        Serial.print(
            raw_gyro_z_dps,
            4
        );

        Serial.print(" / ");

        Serial.print(
            gyro_bias_z_dps,
            4
        );

        Serial.print(" / ");

        Serial.print(
            filtered_gyro_z_dps,
            4
        );

        Serial.print(" / ");

        Serial.println(
            angle_z_deg,
            2
        );
    }
#endif

    IMU_Unlock();

    return 1;
}

void IMU_ResetAngle(void)
{
    if (!IMU_Lock(
            pdMS_TO_TICKS(
                IMU_I2C_TIMEOUT_MS
            )))
    {
        return;
    }

    angle_x_deg = 0.0f;
    angle_y_deg = 0.0f;
    angle_z_deg = 0.0f;

    /*
        Clear integration history so an old angular velocity does not
        create a small jump after reset.
    */
    previous_gyro_x_dps =
        filtered_gyro_x_dps;

    previous_gyro_y_dps =
        filtered_gyro_y_dps;

    previous_gyro_z_dps =
        filtered_gyro_z_dps;

    last_read_time_us =
        micros();

    IMU_Unlock();
}

void IMU_SetAngle(
    float angle_x,
    float angle_y,
    float angle_z)
{
    if (!IMU_Lock(
            pdMS_TO_TICKS(
                IMU_I2C_TIMEOUT_MS
            )))
    {
        return;
    }

    angle_x_deg = angle_x;
    angle_y_deg = angle_y;
    angle_z_deg = angle_z;

    previous_gyro_x_dps =
        filtered_gyro_x_dps;

    previous_gyro_y_dps =
        filtered_gyro_y_dps;

    previous_gyro_z_dps =
        filtered_gyro_z_dps;

    last_read_time_us =
        micros();

    IMU_Unlock();
}

uint8_t IMU_GetAddress(void)
{
    return imu_address;
}