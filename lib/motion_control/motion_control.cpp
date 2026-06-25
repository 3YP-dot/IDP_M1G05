#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "motion_control.h"
#include "motor.h"
#include "imu.h"
#include "encoder.h"
#include "PID.h"

/*
    Motor directions from the current robot wiring:

    Forward:
        Motor A = negative
        Motor B = positive

    Backward:
        Motor A = positive
        Motor B = negative

    Right turn:
        Motor A = positive
        Motor B = positive

    Left turn:
        Motor A = negative
        Motor B = negative
*/

// ============================================================
// IMU sign
// ============================================================

#define IMU_Z_SIGN                       -1.0f

// ============================================================
// Turning PID
// ============================================================

/*
    The loaded robot only moves reliably from 80% to 100% power.

    PID output is normalized into this usable power range. Both wheels
    remain active continuously during the complete turn.

    There is no predictive early stop, no settling pause and no automatic
    correction restart. The motors stop exactly once when the measured
    angle enters TURN_TOLERANCE_DEG.
*/
#define TURN_PID_KP                       1.6f
#define TURN_PID_KI                       0.0f
#define TURN_PID_KD                       0.02f

#define TURN_PID_TAU_SECONDS              0.05f
#define TURN_PID_OUTPUT_LIMIT           100.0f
#define TURN_PID_INTEGRAL_LIMIT          20.0f

#define TURN_MIN_POWER                   85.0f
#define TURN_MAX_POWER                  100.0f

/*
    In-place turn wheel balancing.

    Motor A is the mechanically tighter wheel on the current robot, so it
    receives a fixed starting boost. Encoder totals are then compared
    during the turn to keep both wheels rotating by similar amounts.

    A positive balance error means Motor A has moved farther than Motor B:
        reduce Motor A slightly and boost Motor B.

    A negative balance error means Motor B has moved farther:
        boost Motor A and reduce Motor B.
*/
#define TURN_MOTOR_A_EXTRA_POWER_PERCENT  10.0f
#define TURN_MOTOR_B_EXTRA_POWER_PERCENT  0.0f
#define TURN_ENCODER_BALANCE_KP            0.15f
#define TURN_ENCODER_BALANCE_MAX_CORRECTION 5.0f

#define TURN_TOLERANCE_DEG                1.0f

#define TURN_CONTROL_INTERVAL_MS         20UL
#define TURN_CONTROL_DT_SECONDS           0.020f


/*
    Continuous two-wheel turning.

    Both wheels move at the same time in opposite physical directions,
    producing an in-place turn. No one-wheel pivot and no turn pulses are
    used.

    The existing motor wiring means both motor commands use the same
    signed value:
        positive = right turn
        negative = left turn
*/

#define TURN_TIMEOUT_MS               20000UL
#define TURN_WRONG_DIRECTION_LIMIT_DEG   12.0f
#define TURN_EXTRA_ANGLE_LIMIT_DEG       35.0f
#define TURN_NO_PROGRESS_TIMEOUT_MS    2500UL
#define TURN_PROGRESS_DEG                 0.5f

/*
    Low-encoder-movement turning protection.

    During an active turn, measure the combined absolute encoder counts
    from both wheels over a 3-second window.

    If fewer than 4 combined counts are produced in that time, the robot
    is treated as mechanically stalled. This also catches the case where
    the wheels only twitch by one or two pulses near the final angle.
*/
#define TURN_LOW_ENCODER_WINDOW_MS      3000UL
#define TURN_LOW_ENCODER_MIN_COUNTS        4L

// ============================================================
// Distance
// ============================================================

#define AUTONOMOUS_COUNTS_PER_REVOLUTION 1056.0f
#define AUTONOMOUS_WHEEL_DIAMETER_M      0.060f
#define AUTONOMOUS_DISTANCE_CALIBRATION  0.8701f

#define AUTONOMOUS_MIN_DRIVE_POWER       80.0f
#define AUTONOMOUS_MAX_DRIVE_POWER      100.0f
#define AUTONOMOUS_SLOW_ZONE_RATIO        0.25f

#define AUTONOMOUS_CONTROL_INTERVAL_MS   10UL
#define AUTONOMOUS_STALL_TIMEOUT_MS    1500UL
#define AUTONOMOUS_DISTANCE_TIMEOUT_MS 30000UL
#define AUTONOMOUS_PROGRESS_COUNTS        2.0f

#define AUTONOMOUS_MAX_ABS_DISTANCE_M     5.0f
#define AUTONOMOUS_ZERO_DISTANCE_M        0.005f

/*
    Encoder balancing.

    The correction is based on count difference during each control
    interval. The slower wheel is boosted; the faster wheel is not
    reduced below the robot's minimum usable power.
*/
#define ENCODER_BALANCE_KP                0.90f
#define ENCODER_BALANCE_FILTER             0.35f
#define ENCODER_BALANCE_MAX_CORRECTION    15.0f

/*
    Permanent wheel-friction compensation.

    Set RIGHT_WHEEL_IS_MOTOR_B to 1 when Motor B drives the right wheel.
    Set it to 0 when Motor A drives the right wheel.

    The right wheel receives extra power because it has more friction.
    The opposite wheel is reduced slightly so the controller still has
    useful correction headroom below the 100% maximum.
*/
#define RIGHT_WHEEL_IS_MOTOR_B                0
#define RIGHT_WHEEL_EXTRA_POWER_PERCENT     6.0f
#define OTHER_WHEEL_REDUCTION_PERCENT       3.0f


// ============================================================
// Continuous straight-line IMU PID
// ============================================================

/*
    Faster straight-heading response:
        - 100 Hz control loop
        - higher proportional and derivative gains
        - smaller deadband
        - faster correction ramp

    With a 90% base command and a +/-10% correction limit, the controller
    can quickly command approximately 80% on one wheel and 100% on the
    other while remaining inside the confirmed usable motor range.
*/

#define STRAIGHT_DEFAULT_POWER             90.0f

#define STRAIGHT_HEADING_KP                 1.20f
#define STRAIGHT_HEADING_KI                 0.02f
#define STRAIGHT_HEADING_KD                 0.18f

#define STRAIGHT_HEADING_DEADBAND_DEG       0.80f
#define STRAIGHT_INTEGRAL_LIMIT             3.00f
#define STRAIGHT_CORRECTION_LIMIT          10.00f

#define STRAIGHT_CORRECTION_SLEW            1.00f

#define STRAIGHT_CONTROL_INTERVAL_MS       10UL
#define STRAIGHT_CONTROL_DT_SECONDS         0.010f

#define STRAIGHT_MAX_SAFE_ERROR_DEG        70.0f
#define STRAIGHT_STILL_GYRO_DPS             1.00f

/*
    Do not abort a turn because of one temporary I2C/IMU read miss.
    Five consecutive misses at the 20 ms task interval are tolerated
    before the IMU is considered unavailable.
*/
#define MOTION_IMU_FAILURE_LIMIT                5
#define MOTION_IMU_STALE_TIMEOUT_MS           250UL

/*
    Automatically detect whether the integrated Z angle has the same sign
    as the requested physical turn. This prevents an immediate
    wrong-direction failure when the installed MPU9250 orientation uses
    the opposite Z-axis sign.
*/
#define TURN_SIGN_DETECT_ANGLE_DEG             2.0f


// ============================================================
// Internal state
// ============================================================

static volatile int stop_requested = 0;

static float debug_target_angle = 0.0f;
static float debug_current_angle = 0.0f;
static float debug_error_angle = 0.0f;

static float debug_target_distance_m = 0.0f;
static float debug_current_distance_m = 0.0f;
static float debug_remaining_distance_m = 0.0f;

static volatile MotionControl_AutonomousState autonomous_state =
    MOTION_AUTONOMOUS_IDLE;

static void (*service_callback)(void) = NULL;

/*
    One task owns IMU_Read(). All turns and webpage getters consume these
    stored values instead of reading the IMU again.
*/
static portMUX_TYPE motion_state_mux =
    portMUX_INITIALIZER_UNLOCKED;

static volatile int imu_ready = 0;

static volatile float continuous_power_up_angle_deg = 0.0f;
static volatile float continuous_gyro_z_dps = 0.0f;
static volatile unsigned long continuous_imu_last_update_ms = 0UL;

static volatile float straight_start_angle_deg = 0.0f;
static volatile float straight_relative_heading_deg = 0.0f;
static volatile float straight_heading_error_deg = 0.0f;

static volatile float straight_p_term = 0.0f;
static volatile float straight_i_term = 0.0f;
static volatile float straight_d_term = 0.0f;

static volatile float straight_requested_correction = 0.0f;
static volatile float straight_applied_correction = 0.0f;

static volatile float straight_base_power =
    STRAIGHT_DEFAULT_POWER;

static volatile float debug_motor_a_percent = 0.0f;
static volatile float debug_motor_b_percent = 0.0f;

static volatile MotionControl_StraightMode straight_mode =
    MOTION_STRAIGHT_STOPPED;

static volatile int straight_controller_reset_requested = 0;

/*
    Continuous power-up angle captured at the beginning of a blocking
    angle turn. The IMU itself is not reset.
*/
static volatile float turn_start_power_up_angle_deg = 0.0f;

/*
    Applied only to the relative angle used by a blocking turn.
    It is reset and detected again for every new turn command.
*/
static volatile float turn_measurement_sign = 1.0f;
static volatile int turn_measurement_sign_locked = 0;

static TaskHandle_t motion_imu_task_handle = NULL;

// ============================================================
// Helpers
// ============================================================

static float ClampFloat(float value,
                        float minimum,
                        float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }

    if (value < minimum)
    {
        return minimum;
    }

    return value;
}

static float AbsoluteFloat(float value)
{
    return value >= 0.0f
        ? value
        : -value;
}


static float MoveToward(
    float current,
    float target,
    float maximum_step)
{
    if (target > current + maximum_step)
    {
        return current + maximum_step;
    }

    if (target < current - maximum_step)
    {
        return current - maximum_step;
    }

    return target;
}


static int64_t AbsoluteInt64(int64_t value)
{
    return value >= 0
        ? value
        : -value;
}

static void MotionControl_UpdateDebug(
    float target,
    float current,
    float error)
{
    debug_target_angle = target;
    debug_current_angle = current;
    debug_error_angle = error;
}

static void MotionControl_UpdateDistanceDebug(
    float target_distance_m,
    float current_distance_m,
    float remaining_distance_m)
{
    debug_target_distance_m =
        target_distance_m;

    debug_current_distance_m =
        current_distance_m;

    debug_remaining_distance_m =
        remaining_distance_m;
}

static void MotionControl_Service(void)
{
    if (service_callback != NULL)
    {
        service_callback();
    }
}

void MotionControl_SetServiceCallback(
    void (*callback)(void))
{
    service_callback = callback;
}

void MotionControl_GetDebug(
    float *target_angle,
    float *current_angle,
    float *error_angle)
{
    if (target_angle != NULL)
    {
        *target_angle =
            debug_target_angle;
    }

    if (current_angle != NULL)
    {
        *current_angle =
            debug_current_angle;
    }

    if (error_angle != NULL)
    {
        *error_angle =
            debug_error_angle;
    }
}

void MotionControl_GetDistanceDebug(
    float *target_distance_m,
    float *current_distance_m,
    float *remaining_distance_m)
{
    if (target_distance_m != NULL)
    {
        *target_distance_m =
            debug_target_distance_m;
    }

    if (current_distance_m != NULL)
    {
        *current_distance_m =
            debug_current_distance_m;
    }

    if (remaining_distance_m != NULL)
    {
        *remaining_distance_m =
            debug_remaining_distance_m;
    }
}


void MotionControl_GetHeadingStatus(
    float *power_up_angle_deg,
    float *movement_start_angle_deg,
    float *relative_heading_deg,
    float *heading_error_deg,
    float *gyro_z_dps,
    float *correction_percent,
    float *motor_a_percent,
    float *motor_b_percent)
{
    portENTER_CRITICAL(
        &motion_state_mux
    );

    if (power_up_angle_deg != NULL)
    {
        *power_up_angle_deg =
            continuous_power_up_angle_deg;
    }

    if (movement_start_angle_deg != NULL)
    {
        *movement_start_angle_deg =
            straight_start_angle_deg;
    }

    if (relative_heading_deg != NULL)
    {
        *relative_heading_deg =
            straight_relative_heading_deg;
    }

    if (heading_error_deg != NULL)
    {
        *heading_error_deg =
            straight_heading_error_deg;
    }

    if (gyro_z_dps != NULL)
    {
        *gyro_z_dps =
            continuous_gyro_z_dps;
    }

    if (correction_percent != NULL)
    {
        *correction_percent =
            straight_applied_correction;
    }

    if (motor_a_percent != NULL)
    {
        *motor_a_percent =
            debug_motor_a_percent;
    }

    if (motor_b_percent != NULL)
    {
        *motor_b_percent =
            debug_motor_b_percent;
    }

    portEXIT_CRITICAL(
        &motion_state_mux
    );
}

int MotionControl_IsIMUReady(void)
{
    return imu_ready;
}

MotionControl_StraightMode
MotionControl_GetStraightMode(void)
{
    return straight_mode;
}

MotionControl_AutonomousState
MotionControl_GetAutonomousState(void)
{
    return autonomous_state;
}

// ============================================================
// Motor operations
// ============================================================

void MotionControl_Stop(void)
{
    portENTER_CRITICAL(
        &motion_state_mux
    );

    straight_mode =
        MOTION_STRAIGHT_STOPPED;

    straight_controller_reset_requested =
        1;

    straight_applied_correction = 0.0f;
    straight_requested_correction = 0.0f;

    debug_motor_a_percent = 0.0f;
    debug_motor_b_percent = 0.0f;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    MotorPWM_StopAll();
}

void MotionControl_RequestStop(void)
{
    stop_requested = 1;
    MotionControl_Stop();
}

void MotionControl_CaptureStraightHeading(void)
{
    portENTER_CRITICAL(
        &motion_state_mux
    );

    straight_start_angle_deg =
        continuous_power_up_angle_deg;

    straight_relative_heading_deg =
        0.0f;

    straight_heading_error_deg =
        0.0f;

    straight_p_term = 0.0f;
    straight_i_term = 0.0f;
    straight_d_term = 0.0f;

    straight_requested_correction =
        0.0f;

    straight_applied_correction =
        0.0f;

    straight_controller_reset_requested =
        1;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    MotionControl_UpdateDebug(
        0.0f,
        0.0f,
        0.0f
    );
}

void MotionControl_ResetHeading(void)
{
    /*
        Preserve the continuously integrated power-up angle.
        Only capture a new straight-line reference.
    */
    MotionControl_CaptureStraightHeading();
}

void MotionControl_StopStraight(void)
{
    MotionControl_Stop();
}

static void MotionControl_TurnMotor(
    float signed_base_power,
    float encoder_balance_correction)
{
    float direction =
        signed_base_power >= 0.0f
            ? 1.0f
            : -1.0f;

    float base_power =
        AbsoluteFloat(
            signed_base_power
        );

    /*
        Start with independent wheel magnitudes.

        The motor installation is mirrored:
            same positive electrical sign:
                Motor A physically drives one direction
                Motor B physically drives the opposite direction

        Therefore, using the same signed command on both motors creates a
        centre rotation: one wheel moves forward and the other reverses.
    */
    float motor_a_power =
        base_power +
        TURN_MOTOR_A_EXTRA_POWER_PERCENT;

    float motor_b_power =
        base_power +
        TURN_MOTOR_B_EXTRA_POWER_PERCENT;

    /*
        Encoder balancing is split symmetrically.

        Positive correction:
            Motor A moved farther, so slow A and boost B.

        Negative correction:
            Motor B moved farther, so boost A and slow B.
    */
    motor_a_power -=
        encoder_balance_correction *
        0.5f;

    motor_b_power +=
        encoder_balance_correction *
        0.5f;

    motor_a_power =
        ClampFloat(
            motor_a_power,
            TURN_MIN_POWER,
            100.0f
        );

    motor_b_power =
        ClampFloat(
            motor_b_power,
            TURN_MIN_POWER,
            100.0f
        );

    MotorPWM_SetPercent(
        MOTORA,
        direction *
        motor_a_power
    );

    MotorPWM_SetPercent(
        MOTORB,
        direction *
        motor_b_power
    );

    portENTER_CRITICAL(
        &motion_state_mux
    );

    debug_motor_a_percent =
        motor_a_power;

    debug_motor_b_percent =
        motor_b_power;

    portEXIT_CRITICAL(
        &motion_state_mux
    );
}

/*
    Apply independently calculated wheel magnitudes.

    direction:
        +1 = forward
        -1 = backward
*/
static void MotionControl_SetStraightPowers(
    int direction,
    float motor_a_magnitude,
    float motor_b_magnitude)
{
    /*
        Feed-forward compensation for the mechanically tighter right
        wheel. This is applied before the final 80%-100% safety clamp.

        It is intentionally separate from PID. PID corrects temporary
        heading errors; this trim compensates a repeatable hardware bias.
    */
#if RIGHT_WHEEL_IS_MOTOR_B
    motor_b_magnitude +=
        RIGHT_WHEEL_EXTRA_POWER_PERCENT;

    motor_a_magnitude -=
        OTHER_WHEEL_REDUCTION_PERCENT;
#else
    motor_a_magnitude +=
        RIGHT_WHEEL_EXTRA_POWER_PERCENT;

    motor_b_magnitude -=
        OTHER_WHEEL_REDUCTION_PERCENT;
#endif

    motor_a_magnitude = ClampFloat(
        motor_a_magnitude,
        AUTONOMOUS_MIN_DRIVE_POWER,
        AUTONOMOUS_MAX_DRIVE_POWER
    );

    motor_b_magnitude = ClampFloat(
        motor_b_magnitude,
        AUTONOMOUS_MIN_DRIVE_POWER,
        AUTONOMOUS_MAX_DRIVE_POWER
    );

    if (direction > 0)
    {
        MotorPWM_SetPercent(
            MOTORA,
            -motor_a_magnitude
        );

        MotorPWM_SetPercent(
            MOTORB,
            motor_b_magnitude
        );
    }
    else
    {
        MotorPWM_SetPercent(
            MOTORA,
            motor_a_magnitude
        );

        MotorPWM_SetPercent(
            MOTORB,
            -motor_b_magnitude
        );
    }

    portENTER_CRITICAL(
        &motion_state_mux
    );

    debug_motor_a_percent =
        motor_a_magnitude;

    debug_motor_b_percent =
        motor_b_magnitude;

    portEXIT_CRITICAL(
        &motion_state_mux
    );
}

// ============================================================
// Continuous IMU reader and straight PID task
// ============================================================

static void MotionControl_ContinuousIMUTask(
    void *parameter)
{
    (void)parameter;

    IMU_Data_t imu_data;

    PID_Controller straight_pid;

    PID_Init(
        &straight_pid,
        STRAIGHT_HEADING_KP,
        STRAIGHT_HEADING_KI,
        STRAIGHT_HEADING_KD,
        STRAIGHT_CONTROL_DT_SECONDS,
        0.05f,
        -STRAIGHT_CORRECTION_LIMIT,
        STRAIGHT_CORRECTION_LIMIT
    );

    float local_applied_correction = 0.0f;

    unsigned long last_serial_time =
        0;

    int consecutive_imu_failures =
        0;

    for (;;)
    {
        if (!IMU_Read(
                &imu_data))
        {
            consecutive_imu_failures++;

            /*
                A single I2C read miss must not instantly stop an active
                turn. Keep the last valid angle unless several samples in
                a row fail.
            */
            if (consecutive_imu_failures >=
                MOTION_IMU_FAILURE_LIMIT)
            {
                portENTER_CRITICAL(
                    &motion_state_mux
                );

                imu_ready = 0;
                straight_mode =
                    MOTION_STRAIGHT_STOPPED;

                debug_motor_a_percent = 0.0f;
                debug_motor_b_percent = 0.0f;

                portEXIT_CRITICAL(
                    &motion_state_mux
                );

                MotorPWM_StopAll();

                Serial.println(
                    "Motion IMU failed repeatedly; motors stopped."
                );
            }

            vTaskDelay(
                pdMS_TO_TICKS(
                    STRAIGHT_CONTROL_INTERVAL_MS
                )
            );

            continue;
        }

        consecutive_imu_failures =
            0;

        float signed_power_up_angle =
            imu_data.angle_z_deg *
            IMU_Z_SIGN;

        float signed_gyro_z =
            imu_data.gyro_z_dps *
            IMU_Z_SIGN;

        MotionControl_StraightMode mode_snapshot;
        float start_angle_snapshot;
        float base_power_snapshot;
        int reset_requested_snapshot;

        portENTER_CRITICAL(
            &motion_state_mux
        );

        continuous_power_up_angle_deg =
            signed_power_up_angle;

        continuous_gyro_z_dps =
            signed_gyro_z;

        continuous_imu_last_update_ms =
            millis();

        imu_ready = 1;

        mode_snapshot =
            straight_mode;

        start_angle_snapshot =
            straight_start_angle_deg;

        base_power_snapshot =
            straight_base_power;

        reset_requested_snapshot =
            straight_controller_reset_requested;

        straight_controller_reset_requested =
            0;

        portEXIT_CRITICAL(
            &motion_state_mux
        );

        if (reset_requested_snapshot)
        {
            PID_Reset(
                &straight_pid
            );

            local_applied_correction =
                0.0f;
        }

        float local_relative_heading =
            signed_power_up_angle -
            start_angle_snapshot;

        float local_error =
            0.0f -
            local_relative_heading;

        if (!isfinite(
                local_relative_heading) ||
            !isfinite(local_error) ||
            !isfinite(signed_gyro_z))
        {
            MotionControl_Stop();

            vTaskDelay(
                pdMS_TO_TICKS(
                    STRAIGHT_CONTROL_INTERVAL_MS
                )
            );

            continue;
        }

        if (mode_snapshot ==
            MOTION_STRAIGHT_STOPPED)
        {
            PID_Reset(
                &straight_pid
            );

            local_applied_correction =
                0.0f;

            portENTER_CRITICAL(
                &motion_state_mux
            );

            straight_relative_heading_deg =
                local_relative_heading;

            straight_heading_error_deg =
                local_error;

            straight_p_term = 0.0f;
            straight_i_term = 0.0f;
            straight_d_term = 0.0f;

            straight_requested_correction =
                0.0f;

            straight_applied_correction =
                0.0f;

            portEXIT_CRITICAL(
                &motion_state_mux
            );

            vTaskDelay(
                pdMS_TO_TICKS(
                    STRAIGHT_CONTROL_INTERVAL_MS
                )
            );

            continue;
        }

        if (AbsoluteFloat(
                local_relative_heading) >
            STRAIGHT_MAX_SAFE_ERROR_DEG)
        {
            Serial.println(
                "Straight PID stopped: heading safety limit."
            );

            MotionControl_Stop();

            vTaskDelay(
                pdMS_TO_TICKS(
                    STRAIGHT_CONTROL_INTERVAL_MS
                )
            );

            continue;
        }

        float local_p = 0.0f;
        float local_i = 0.0f;
        float local_d = 0.0f;
        float local_requested_correction = 0.0f;

        if (AbsoluteFloat(local_error) <=
                STRAIGHT_HEADING_DEADBAND_DEG &&
            AbsoluteFloat(signed_gyro_z) <=
                STRAIGHT_STILL_GYRO_DPS)
        {
            /*
                Do not chase tiny IMU noise. Resetting here also prevents
                the integral term from holding an unnecessary correction.
            */
            PID_Reset(
                &straight_pid
            );

            local_requested_correction =
                0.0f;
        }
        else
        {
            local_requested_correction =
                PID_Update(
                    &straight_pid,
                    0.0f,
                    local_relative_heading
                );

            /*
                The shared PID library clamps the complete output. Apply
                the project's tighter straight-line integral limit too.
            */
            straight_pid.integrator =
                ClampFloat(
                    straight_pid.integrator,
                    -STRAIGHT_INTEGRAL_LIMIT,
                    STRAIGHT_INTEGRAL_LIMIT
                );

            local_p =
                STRAIGHT_HEADING_KP *
                local_error;

            local_i =
                straight_pid.integrator;

            local_d =
                STRAIGHT_HEADING_KD *
                straight_pid.differentiator;

            local_requested_correction =
                ClampFloat(
                    local_p +
                    local_i +
                    local_d,
                    -STRAIGHT_CORRECTION_LIMIT,
                    STRAIGHT_CORRECTION_LIMIT
                );
        }

        local_applied_correction =
            MoveToward(
                local_applied_correction,
                local_requested_correction,
                STRAIGHT_CORRECTION_SLEW
            );

        float motor_a_magnitude;
        float motor_b_magnitude;

        if (mode_snapshot ==
            MOTION_STRAIGHT_FORWARD)
        {
            motor_a_magnitude =
                base_power_snapshot -
                local_applied_correction;

            motor_b_magnitude =
                base_power_snapshot +
                local_applied_correction;

            MotionControl_SetStraightPowers(
                1,
                motor_a_magnitude,
                motor_b_magnitude
            );
        }
        else
        {
            /*
                Steering effect reverses while backing up.
            */
            motor_a_magnitude =
                base_power_snapshot +
                local_applied_correction;

            motor_b_magnitude =
                base_power_snapshot -
                local_applied_correction;

            MotionControl_SetStraightPowers(
                -1,
                motor_a_magnitude,
                motor_b_magnitude
            );
        }

        portENTER_CRITICAL(
            &motion_state_mux
        );

        straight_relative_heading_deg =
            local_relative_heading;

        straight_heading_error_deg =
            local_error;

        straight_p_term =
            local_p;

        straight_i_term =
            local_i;

        straight_d_term =
            local_d;

        straight_requested_correction =
            local_requested_correction;

        straight_applied_correction =
            local_applied_correction;

        portEXIT_CRITICAL(
            &motion_state_mux
        );

        MotionControl_UpdateDebug(
            0.0f,
            local_relative_heading,
            local_error
        );

        if (millis() -
                last_serial_time >=
            250UL)
        {
            last_serial_time =
                millis();

            Serial.print(
                "Straight angle/start/relative/error/P/I/D/correction/A/B: "
            );

            Serial.print(
                signed_power_up_angle,
                2
            );

            Serial.print(" / ");

            Serial.print(
                start_angle_snapshot,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_relative_heading,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_error,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_p,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_i,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_d,
                2
            );

            Serial.print(" / ");

            Serial.print(
                local_applied_correction,
                2
            );

            Serial.print(" / ");

            Serial.print(
                debug_motor_a_percent,
                1
            );

            Serial.print(" / ");

            Serial.println(
                debug_motor_b_percent,
                1
            );
        }

        vTaskDelay(
            pdMS_TO_TICKS(
                STRAIGHT_CONTROL_INTERVAL_MS
            )
        );
    }
}

int MotionControl_StartStraight(
    int direction,
    float speed_percent)
{
    if (!imu_ready)
    {
        Serial.println(
            "Straight PID rejected: IMU is not ready."
        );

        return 0;
    }

    MotionControl_StraightMode requested_mode;

    if (direction > 0)
    {
        requested_mode =
            MOTION_STRAIGHT_FORWARD;
    }
    else if (direction < 0)
    {
        requested_mode =
            MOTION_STRAIGHT_BACKWARD;
    }
    else
    {
        MotionControl_Stop();
        return 0;
    }

    speed_percent =
        ClampFloat(
            AbsoluteFloat(speed_percent),
            AUTONOMOUS_MIN_DRIVE_POWER,
            AUTONOMOUS_MAX_DRIVE_POWER
        );

    stop_requested = 0;

    MotorPWM_StopAll();
    delay(40);

    portENTER_CRITICAL(
        &motion_state_mux
    );

    straight_base_power =
        speed_percent;

    straight_start_angle_deg =
        continuous_power_up_angle_deg;

    straight_relative_heading_deg =
        0.0f;

    straight_heading_error_deg =
        0.0f;

    straight_p_term = 0.0f;
    straight_i_term = 0.0f;
    straight_d_term = 0.0f;

    straight_requested_correction =
        0.0f;

    straight_applied_correction =
        0.0f;

    straight_controller_reset_requested =
        1;

    straight_mode =
        requested_mode;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    MotionControl_UpdateDebug(
        0.0f,
        0.0f,
        0.0f
    );

    return 1;
}

// ============================================================
// Initialization
// ============================================================

int MotionControl_Init(
    int imu_sda_pin,
    int imu_scl_pin)
{
    if (!MotorPWM_Init())
    {
        Serial.println(
            "MotorPWM_Init failed."
        );

        return 0;
    }

    MotionControl_Stop();

    if (!Encoder_Init(
            AUTONOMOUS_COUNTS_PER_REVOLUTION,
            AUTONOMOUS_WHEEL_DIAMETER_M))
    {
        Serial.println(
            "Encoder_Init failed."
        );

        return 0;
    }

    /*
        For the full project, start Wi-Fi before calling this function.
        IMU_Init performs startup settling and gyro calibration.
    */
    if (!IMU_Init(
            imu_sda_pin,
            imu_scl_pin))
    {
        Serial.println(
            "IMU_Init failed."
        );

        imu_ready = 0;
        return 0;
    }

    /*
        Read once before creating the task so the first captured angle is
        valid.
    */
    IMU_Data_t initial_data;

    if (!IMU_Read(
            &initial_data))
    {
        Serial.println(
            "Initial IMU read failed."
        );

        imu_ready = 0;
        return 0;
    }

    portENTER_CRITICAL(
        &motion_state_mux
    );

    continuous_power_up_angle_deg =
        initial_data.angle_z_deg *
        IMU_Z_SIGN;

    continuous_gyro_z_dps =
        initial_data.gyro_z_dps *
        IMU_Z_SIGN;

    continuous_imu_last_update_ms =
        millis();

    straight_start_angle_deg =
        continuous_power_up_angle_deg;

    straight_relative_heading_deg =
        0.0f;

    straight_heading_error_deg =
        0.0f;

    straight_mode =
        MOTION_STRAIGHT_STOPPED;

    straight_controller_reset_requested =
        1;

    imu_ready = 1;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    MotionControl_UpdateDebug(
        0.0f,
        0.0f,
        0.0f
    );

    MotionControl_UpdateDistanceDebug(
        0.0f,
        0.0f,
        0.0f
    );

    autonomous_state =
        MOTION_AUTONOMOUS_IDLE;

    BaseType_t task_result =
        xTaskCreatePinnedToCore(
            MotionControl_ContinuousIMUTask,
            "motion_imu_pid",
            7168,
            NULL,
            3,
            &motion_imu_task_handle,
            1
        );

    if (task_result != pdPASS)
    {
        Serial.println(
            "Unable to create motion IMU/PID task."
        );

        imu_ready = 0;
        MotionControl_Stop();

        return 0;
    }

    Serial.println(
        "Motion control IMU/PID task ready."
    );

    return 1;
}

// ============================================================
// IMU turn reading
// ============================================================

static int MotionControl_ReadTurnAngle(
    float target_angle_deg,
    float *current_angle,
    float *error)
{
    if (current_angle == NULL ||
        error == NULL)
    {
        Serial.println(
            "Turn failed: invalid angle output pointer."
        );

        return 0;
    }

    float power_up_angle_snapshot;
    float turn_start_snapshot;
    float sign_snapshot;
    int sign_locked_snapshot;
    int imu_ready_snapshot;
    unsigned long imu_update_snapshot;

    portENTER_CRITICAL(
        &motion_state_mux
    );

    power_up_angle_snapshot =
        continuous_power_up_angle_deg;

    turn_start_snapshot =
        turn_start_power_up_angle_deg;

    sign_snapshot =
        turn_measurement_sign;

    sign_locked_snapshot =
        turn_measurement_sign_locked;

    imu_ready_snapshot =
        imu_ready;

    imu_update_snapshot =
        continuous_imu_last_update_ms;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    if (!imu_ready_snapshot)
    {
        Serial.println(
            "Turn failed: IMU is not ready during turn."
        );

        return 0;
    }

    if (millis() -
            imu_update_snapshot >
        MOTION_IMU_STALE_TIMEOUT_MS)
    {
        Serial.print(
            "Turn failed: IMU data is stale for "
        );

        Serial.print(
            millis() -
            imu_update_snapshot
        );

        Serial.println(" ms.");

        return 0;
    }

    float raw_relative_angle =
        power_up_angle_snapshot -
        turn_start_snapshot;

    /*
        Detect the sign only after the robot has produced a measurable
        physical turn. Before that, tiny gyro noise is ignored.
    */
    if (!sign_locked_snapshot &&
        AbsoluteFloat(raw_relative_angle) >=
            TURN_SIGN_DETECT_ANGLE_DEG)
    {
        float detected_sign =
            (
                raw_relative_angle *
                target_angle_deg
            ) >= 0.0f
                ? 1.0f
                : -1.0f;

        portENTER_CRITICAL(
            &motion_state_mux
        );

        turn_measurement_sign =
            detected_sign;

        turn_measurement_sign_locked =
            1;

        portEXIT_CRITICAL(
            &motion_state_mux
        );

        sign_snapshot =
            detected_sign;

        Serial.print(
            "Turn IMU sign detected: "
        );

        Serial.println(
            detected_sign,
            0
        );
    }

    *current_angle =
        raw_relative_angle *
        sign_snapshot;

    *error =
        target_angle_deg -
        *current_angle;

    MotionControl_UpdateDebug(
        target_angle_deg,
        *current_angle,
        *error
    );

    return 1;
}

static int MotionControl_CheckTurnSafety(
    float target_angle_deg,
    float current_angle,
    float error)
{
    if (!isfinite(current_angle) ||
        !isfinite(error))
    {
        Serial.println(
            "Turn failed: invalid IMU angle."
        );

        return 0;
    }

    /*
        The measured angle must not travel more than the configured
        number of degrees opposite to the requested turn.

        Do not multiply current_angle by target_angle_deg here. For a
        90-degree command, the old product test could fail after only
        about 0.14 degree of opposite IMU noise:

            -0.14 * 90 = -12.6

        The intended safety condition is an actual wrong-way angle larger
        than TURN_WRONG_DIRECTION_LIMIT_DEG.
    */
    bool wrong_direction =
        (
            target_angle_deg > 0.0f &&
            current_angle <
                -TURN_WRONG_DIRECTION_LIMIT_DEG
        ) ||
        (
            target_angle_deg < 0.0f &&
            current_angle >
                TURN_WRONG_DIRECTION_LIMIT_DEG
        );

    if (wrong_direction)
    {
        Serial.print(
            "Turn failed: IMU angle moved in wrong direction. "
        );

        Serial.print(
            "Target/current: "
        );

        Serial.print(
            target_angle_deg,
            2
        );

        Serial.print(" / ");

        Serial.println(
            current_angle,
            2
        );

        return 0;
    }

    float hard_limit =
        AbsoluteFloat(target_angle_deg) +
        TURN_EXTRA_ANGLE_LIMIT_DEG;

    if (AbsoluteFloat(current_angle) >
        hard_limit)
    {
        Serial.println(
            "Turn failed: angle exceeded safety limit."
        );

        return 0;
    }

    return 1;
}

/*
    Read the IMU continuously during a motor pulse or settling pause.

    Return:
        0 = stopped or failed
        1 = duration complete
        2 = acceptable target reached
*/
static int MotionControl_TrackTurnFor(
    unsigned long duration_ms,
    float target_angle_deg,
    int stop_when_acceptable)
{
    unsigned long start_time =
        millis();

    while (millis() - start_time <
           duration_ms)
    {
        MotionControl_Service();

        if (stop_requested)
        {
            MotionControl_Stop();
            return 0;
        }

        float current_angle = 0.0f;
        float error = 0.0f;

        if (!MotionControl_ReadTurnAngle(
                target_angle_deg,
                &current_angle,
                &error))
        {
            MotionControl_Stop();
            return 0;
        }

        if (!MotionControl_CheckTurnSafety(
                target_angle_deg,
                current_angle,
                error))
        {
            MotionControl_Stop();
            return 0;
        }

        if (stop_when_acceptable &&
            AbsoluteFloat(error) <=
                TURN_TOLERANCE_DEG)
        {
            MotionControl_Stop();
            return 2;
        }

        delay(1);
    }

    return 1;
}

// ============================================================
// Turning
// ============================================================

int MotionControl_TurnAngle(
    float target_angle_deg)
{
    stop_requested = 0;

    if (!isfinite(target_angle_deg))
    {
        MotionControl_Stop();

        Serial.println(
            "Turn rejected: invalid target angle."
        );

        return 0;
    }

    if (AbsoluteFloat(target_angle_deg) <=
        TURN_TOLERANCE_DEG)
    {
        MotionControl_Stop();

        MotionControl_UpdateDebug(
            target_angle_deg,
            0.0f,
            target_angle_deg
        );

        Serial.println(
            "Turn accepted without movement."
        );

        return 1;
    }

    MotionControl_Stop();
    delay(80);

    if (!imu_ready)
    {
        Serial.println(
            "Turn rejected: IMU is not ready."
        );

        return 0;
    }

    portENTER_CRITICAL(
        &motion_state_mux
    );

    turn_start_power_up_angle_deg =
        continuous_power_up_angle_deg;

    turn_measurement_sign =
        1.0f;

    turn_measurement_sign_locked =
        0;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    PID_Controller turn_pid;

    PID_Init(
        &turn_pid,
        TURN_PID_KP,
        TURN_PID_KI,
        TURN_PID_KD,
        TURN_CONTROL_DT_SECONDS,
        TURN_PID_TAU_SECONDS,
        -TURN_PID_OUTPUT_LIMIT,
        TURN_PID_OUTPUT_LIMIT
    );

    MotionControl_UpdateDebug(
        target_angle_deg,
        0.0f,
        target_angle_deg
    );

    unsigned long start_time =
        millis();

    unsigned long last_progress_time =
        start_time;

    unsigned long last_print_time =
        0;

    /*
        Low-encoder-movement monitor used only while the externally
        visible state is MOTION_AUTONOMOUS_TURNING.

        Counts are checked over a complete time window instead of
        requiring an exact encoder change on every loop iteration.
    */
    int32_t low_encoder_window_start_a =
        Encoder_GetCount(
            ENCODER_MOTOR_A
        );

    int32_t low_encoder_window_start_b =
        Encoder_GetCount(
            ENCODER_MOTOR_B
        );

    unsigned long low_encoder_window_start_ms =
        start_time;

    /*
        Separate encoder references for centre-turn wheel balancing.
        These totals are measured from the beginning of this turn.
    */
    int32_t turn_balance_start_count_a =
        low_encoder_window_start_a;

    int32_t turn_balance_start_count_b =
        low_encoder_window_start_b;

    float best_abs_error =
        AbsoluteFloat(
            target_angle_deg
        );

    Serial.println();
    Serial.println(
        "Starting continuous two-wheel PID angle turn."
    );

    while (millis() - start_time <
           TURN_TIMEOUT_MS)
    {
        MotionControl_Service();

        if (stop_requested)
        {
            MotionControl_Stop();

            Serial.println(
                "Turn stopped."
            );

            return 0;
        }

        float current_angle = 0.0f;
        float error = 0.0f;

        if (!MotionControl_ReadTurnAngle(
                target_angle_deg,
                &current_angle,
                &error))
        {
            MotionControl_Stop();

            Serial.println(
                "Turn failed: IMU read."
            );

            return 0;
        }

        if (!MotionControl_CheckTurnSafety(
                target_angle_deg,
                current_angle,
                error))
        {
            MotionControl_Stop();
            return 0;
        }

        float abs_error =
            AbsoluteFloat(error);

        /*
            Stop the turn when the wheels produce too few encoder counts
            over the configured 3-second window.

            Combined counts from both continuously driven wheels are
            used. A total below the threshold means the robot is not
            making useful turning movement.
        */
        if (autonomous_state ==
            MOTION_AUTONOMOUS_TURNING)
        {
            int32_t current_turn_count_a =
                Encoder_GetCount(
                    ENCODER_MOTOR_A
                );

            int32_t current_turn_count_b =
                Encoder_GetCount(
                    ENCODER_MOTOR_B
                );

            unsigned long encoder_window_elapsed_ms =
                millis() -
                low_encoder_window_start_ms;

            if (encoder_window_elapsed_ms >=
                TURN_LOW_ENCODER_WINDOW_MS)
            {
                int64_t encoder_delta_a =
                    (int64_t)current_turn_count_a -
                    (int64_t)low_encoder_window_start_a;

                int64_t encoder_delta_b =
                    (int64_t)current_turn_count_b -
                    (int64_t)low_encoder_window_start_b;

                int64_t combined_encoder_counts =
                    AbsoluteInt64(
                        encoder_delta_a
                    ) +
                    AbsoluteInt64(
                        encoder_delta_b
                    );

                if (combined_encoder_counts <
                    TURN_LOW_ENCODER_MIN_COUNTS)
                {
                    MotionControl_Stop();

                    autonomous_state =
                        MOTION_AUTONOMOUS_FAILED;

                    Serial.print(
                        "Turn stopped: only "
                    );

                    Serial.print(
                        (long)combined_encoder_counts
                    );

                    Serial.print(
                        " combined encoder counts in "
                    );

                    Serial.print(
                        TURN_LOW_ENCODER_WINDOW_MS
                    );

                    Serial.println(
                        " ms."
                    );

                    return 0;
                }

                /*
                    Enough movement occurred. Start a fresh 3-second
                    monitoring window from the current counts.
                */
                low_encoder_window_start_a =
                    current_turn_count_a;

                low_encoder_window_start_b =
                    current_turn_count_b;

                low_encoder_window_start_ms =
                    millis();
            }
        }

        /*
            Single final stop.

            No prediction, no settle/recheck and no restart. Both wheels
            keep turning continuously until the measured angle enters the
            requested tolerance.
        */
        if (abs_error <=
            TURN_TOLERANCE_DEG)
        {
            MotionControl_Stop();

            Serial.print(
                "Continuous PID turn complete. Actual angle: "
            );

            Serial.print(
                current_angle,
                2
            );

            Serial.print(
                " deg, error: "
            );

            Serial.println(
                error,
                2
            );

            return 1;
        }

        if (abs_error <
            best_abs_error -
            TURN_PROGRESS_DEG)
        {
            best_abs_error =
                abs_error;

            last_progress_time =
                millis();
        }

        if (millis() -
                last_progress_time >
            TURN_NO_PROGRESS_TIMEOUT_MS)
        {
            MotionControl_Stop();

            Serial.println(
                "Turn failed: angle made no progress."
            );

            return 0;
        }

        float pid_output =
            PID_Update(
                &turn_pid,
                target_angle_deg,
                current_angle
            );

        turn_pid.integrator =
            ClampFloat(
                turn_pid.integrator,
                -TURN_PID_INTEGRAL_LIMIT,
                TURN_PID_INTEGRAL_LIMIT
            );

        float pid_p =
            TURN_PID_KP *
            error;

        float pid_i =
            turn_pid.integrator;

        float pid_d =
            TURN_PID_KD *
            turn_pid.differentiator;

        pid_output =
            ClampFloat(
                pid_p +
                pid_i +
                pid_d,
                -TURN_PID_OUTPUT_LIMIT,
                TURN_PID_OUTPUT_LIMIT
            );

        /*
            Always choose turn direction from the remaining angle error.

            Do not choose direction from the complete PID output because
            the derivative term can temporarily reverse the PID output
            while the robot is still approaching the target. The PID
            magnitude controls power/pulse width; the error sign controls
            direction. If the robot overshoots, the error sign naturally
            reverses and the controller corrects back.
        */
        float direction =
            error >= 0.0f
                ? 1.0f
                : -1.0f;

        float normalized_output =
            ClampFloat(
                AbsoluteFloat(pid_output) /
                    TURN_PID_OUTPUT_LIMIT,
                0.0f,
                1.0f
            );

        float motor_power =
            TURN_MIN_POWER +
            normalized_output *
            (
                TURN_MAX_POWER -
                TURN_MIN_POWER
            );

        /*
            Compare total encoder movement from the beginning of the turn.
            This keeps both wheels active and helps the chassis rotate
            around its centre rather than dragging one stationary wheel.
        */
        int32_t turn_balance_count_a =
            Encoder_GetCount(
                ENCODER_MOTOR_A
            );

        int32_t turn_balance_count_b =
            Encoder_GetCount(
                ENCODER_MOTOR_B
            );

        float turn_total_a =
            (float)AbsoluteInt64(
                (int64_t)turn_balance_count_a -
                (int64_t)turn_balance_start_count_a
            );

        float turn_total_b =
            (float)AbsoluteInt64(
                (int64_t)turn_balance_count_b -
                (int64_t)turn_balance_start_count_b
            );

        float turn_balance_error =
            turn_total_a -
            turn_total_b;

        float turn_balance_correction =
            ClampFloat(
                TURN_ENCODER_BALANCE_KP *
                turn_balance_error,
                -TURN_ENCODER_BALANCE_MAX_CORRECTION,
                TURN_ENCODER_BALANCE_MAX_CORRECTION
            );

        /*
            Continuous centre rotation.

            For the verified mirrored motor wiring, both electrical
            commands use the same sign. Physically this means:
                one wheel moves forward
                the other wheel moves backward

            The two motor magnitudes are independent so the tighter wheel
            can receive more power and both wheels continue rotating.
        */
        MotionControl_TurnMotor(
            motor_power *
            direction,
            turn_balance_correction
        );

        int tracking_result =
            MotionControl_TrackTurnFor(
                TURN_CONTROL_INTERVAL_MS,
                target_angle_deg,
                0
            );

        if (tracking_result == 0)
        {
            return 0;
        }

        if (millis() -
                last_print_time >=
            200UL)
        {
            last_print_time =
                millis();

            Serial.print(
                "Turn target/current/error/P/I/D/output/base/balance/A/B: "
            );

            Serial.print(
                target_angle_deg,
                1
            );

            Serial.print(" / ");

            Serial.print(
                current_angle,
                1
            );

            Serial.print(" / ");

            Serial.print(
                error,
                1
            );

            Serial.print(" / ");

            Serial.print(
                pid_p,
                2
            );

            Serial.print(" / ");

            Serial.print(
                pid_i,
                2
            );

            Serial.print(" / ");

            Serial.print(
                pid_d,
                2
            );

            Serial.print(" / ");

            Serial.print(
                pid_output,
                2
            );

            Serial.print(" / ");

            Serial.print(
                motor_power,
                1
            );

            Serial.print(" / ");

            Serial.print(
                turn_balance_correction,
                2
            );

            Serial.print(" / ");

            Serial.print(
                debug_motor_a_percent,
                1
            );

            Serial.print(" / ");

            Serial.println(
                debug_motor_b_percent,
                1
            );
        }
    }

    MotionControl_Stop();

    Serial.println(
        "Turn failed: timeout."
    );

    return 0;
}

int MotionControl_TurnRight90(void)
{
    return MotionControl_TurnAngle(
        90.0f
    );
}

int MotionControl_TurnLeft90(void)
{
    return MotionControl_TurnAngle(
        -90.0f
    );
}

/*
    Perform one continuous PID-controlled right turn of 360 degrees.

    There is no intermediate stop, encoder-settling wait, or second
    180-degree command. MotionControl_TurnAngle() controls the complete
    rotation and stops once at the final target.
*/
int MotionControl_Turn360(void)
{
    stop_requested =
        0;

    autonomous_state =
        MOTION_AUTONOMOUS_TURNING;

    Serial.println();
    Serial.println(
        "Starting one continuous 360-degree turn."
    );

    if (!MotionControl_TurnAngle(
            360.0f))
    {
        MotionControl_Stop();

        autonomous_state =
            stop_requested
                ? MOTION_AUTONOMOUS_STOPPED
                : MOTION_AUTONOMOUS_FAILED;

        return 0;
    }

    MotionControl_Stop();

    autonomous_state =
        MOTION_AUTONOMOUS_COMPLETE;

    Serial.println(
        "Continuous 360-degree turn complete."
    );

    return 1;
}

// ============================================================
// Continuous compatibility functions
// ============================================================

void MotionControl_MoveForwardCorrected(
    float speed_percent)
{
    MotionControl_StraightMode mode_snapshot;

    portENTER_CRITICAL(
        &motion_state_mux
    );

    mode_snapshot =
        straight_mode;

    if (mode_snapshot ==
        MOTION_STRAIGHT_FORWARD)
    {
        straight_base_power =
            ClampFloat(
                AbsoluteFloat(speed_percent),
                AUTONOMOUS_MIN_DRIVE_POWER,
                AUTONOMOUS_MAX_DRIVE_POWER
            );
    }

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    if (mode_snapshot !=
        MOTION_STRAIGHT_FORWARD)
    {
        MotionControl_StartStraight(
            1,
            speed_percent
        );
    }
}

void MotionControl_MoveBackwardCorrected(
    float speed_percent)
{
    MotionControl_StraightMode mode_snapshot;

    portENTER_CRITICAL(
        &motion_state_mux
    );

    mode_snapshot =
        straight_mode;

    if (mode_snapshot ==
        MOTION_STRAIGHT_BACKWARD)
    {
        straight_base_power =
            ClampFloat(
                AbsoluteFloat(speed_percent),
                AUTONOMOUS_MIN_DRIVE_POWER,
                AUTONOMOUS_MAX_DRIVE_POWER
            );
    }

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    if (mode_snapshot !=
        MOTION_STRAIGHT_BACKWARD)
    {
        MotionControl_StartStraight(
            -1,
            speed_percent
        );
    }
}

// ============================================================
// Encoder-distance movement with IMU PID heading correction
// ============================================================

int MotionControl_MoveDistance(
    float target_distance_m,
    float speed_percent)
{
    /*
        Stop continuous manual motion. The blocking distance controller
        owns the motor outputs while the dedicated IMU task continues to
        update the shared angle and angular velocity.
    */
    MotionControl_Stop();
    delay(30);

    stop_requested = 0;

    if (!imu_ready)
    {
        autonomous_state =
            MOTION_AUTONOMOUS_FAILED;

        Serial.println(
            "Distance rejected: IMU is not ready."
        );

        return 0;
    }

    if (!isfinite(target_distance_m) ||
        !isfinite(speed_percent))
    {
        MotionControl_Stop();

        autonomous_state =
            MOTION_AUTONOMOUS_FAILED;

        Serial.println(
            "Distance rejected: invalid parameter."
        );

        return 0;
    }

    if (AbsoluteFloat(target_distance_m) >
        AUTONOMOUS_MAX_ABS_DISTANCE_M)
    {
        MotionControl_Stop();

        autonomous_state =
            MOTION_AUTONOMOUS_FAILED;

        Serial.println(
            "Distance rejected: safety limit."
        );

        return 0;
    }

    if (AbsoluteFloat(target_distance_m) <
        AUTONOMOUS_ZERO_DISTANCE_M)
    {
        MotionControl_Stop();

        MotionControl_UpdateDistanceDebug(
            target_distance_m,
            0.0f,
            0.0f
        );

        return 1;
    }

    int direction =
        target_distance_m >= 0.0f
            ? 1
            : -1;

    float target_distance_abs_m =
        AbsoluteFloat(
            target_distance_m
        );

    speed_percent =
        ClampFloat(
            AbsoluteFloat(speed_percent),
            AUTONOMOUS_MIN_DRIVE_POWER,
            AUTONOMOUS_MAX_DRIVE_POWER
        );

    float wheel_circumference_m =
        PI *
        AUTONOMOUS_WHEEL_DIAMETER_M *
        AUTONOMOUS_DISTANCE_CALIBRATION;

    float target_counts =
        target_distance_abs_m /
        wheel_circumference_m *
        AUTONOMOUS_COUNTS_PER_REVOLUTION;

    int32_t start_count_a =
        Encoder_GetCount(
            ENCODER_MOTOR_A
        );

    int32_t start_count_b =
        Encoder_GetCount(
            ENCODER_MOTOR_B
        );

    int32_t previous_count_a =
        start_count_a;

    int32_t previous_count_b =
        start_count_b;

    float distance_start_angle;

    portENTER_CRITICAL(
        &motion_state_mux
    );

    distance_start_angle =
        continuous_power_up_angle_deg;

    straight_start_angle_deg =
        distance_start_angle;

    straight_relative_heading_deg =
        0.0f;

    straight_heading_error_deg =
        0.0f;

    straight_p_term = 0.0f;
    straight_i_term = 0.0f;
    straight_d_term = 0.0f;

    straight_requested_correction =
        0.0f;

    straight_applied_correction =
        0.0f;

    portEXIT_CRITICAL(
        &motion_state_mux
    );

    PID_Controller distance_heading_pid;

    PID_Init(
        &distance_heading_pid,
        STRAIGHT_HEADING_KP,
        STRAIGHT_HEADING_KI,
        STRAIGHT_HEADING_KD,
        AUTONOMOUS_CONTROL_INTERVAL_MS /
            1000.0f,
        0.05f,
        -STRAIGHT_CORRECTION_LIMIT,
        STRAIGHT_CORRECTION_LIMIT
    );

    float filtered_balance_error =
        0.0f;

    float applied_heading_correction =
        0.0f;

    float best_average_counts =
        0.0f;

    unsigned long start_time =
        millis();

    unsigned long last_progress_time =
        start_time;

    unsigned long last_print_time =
        0;

    autonomous_state =
        MOTION_AUTONOMOUS_MOVING;

    MotionControl_UpdateDistanceDebug(
        target_distance_m,
        0.0f,
        target_distance_m
    );

    Serial.println();
    Serial.println(
        "Starting encoder distance move with IMU PID heading."
    );

    while (millis() - start_time <
           AUTONOMOUS_DISTANCE_TIMEOUT_MS)
    {
        MotionControl_Service();

        if (stop_requested)
        {
            MotionControl_Stop();

            autonomous_state =
                MOTION_AUTONOMOUS_STOPPED;

            Serial.println(
                "Distance move stopped."
            );

            return 0;
        }

        // ----------------------------------------------------
        // Encoder distance
        // ----------------------------------------------------

        int32_t current_count_a =
            Encoder_GetCount(
                ENCODER_MOTOR_A
            );

        int32_t current_count_b =
            Encoder_GetCount(
                ENCODER_MOTOR_B
            );

        int64_t total_delta_a =
            (int64_t)current_count_a -
            (int64_t)start_count_a;

        int64_t total_delta_b =
            (int64_t)current_count_b -
            (int64_t)start_count_b;

        float absolute_total_a =
            (float)AbsoluteInt64(
                total_delta_a
            );

        float absolute_total_b =
            (float)AbsoluteInt64(
                total_delta_b
            );

        float average_counts =
            (
                absolute_total_a +
                absolute_total_b
            ) *
            0.5f;

        float travelled_distance_m =
            average_counts /
            AUTONOMOUS_COUNTS_PER_REVOLUTION *
            wheel_circumference_m;

        float remaining_distance_m =
            target_distance_abs_m -
            travelled_distance_m;

        if (remaining_distance_m <
            0.0f)
        {
            remaining_distance_m =
                0.0f;
        }

        MotionControl_UpdateDistanceDebug(
            target_distance_m,
            direction *
                travelled_distance_m,
            direction *
                remaining_distance_m
        );

        if (average_counts >=
            target_counts)
        {
            MotionControl_Stop();

            autonomous_state =
                MOTION_AUTONOMOUS_COMPLETE;

            Serial.print(
                "Distance complete: "
            );

            Serial.print(
                travelled_distance_m,
                3
            );

            Serial.println(" m");

            return 1;
        }

        if (average_counts >=
            best_average_counts +
            AUTONOMOUS_PROGRESS_COUNTS)
        {
            best_average_counts =
                average_counts;

            last_progress_time =
                millis();
        }

        if (millis() -
                last_progress_time >
            AUTONOMOUS_STALL_TIMEOUT_MS)
        {
            MotionControl_Stop();

            autonomous_state =
                MOTION_AUTONOMOUS_FAILED;

            Serial.println(
                "Distance failed: encoder stall."
            );

            return 0;
        }

        // ----------------------------------------------------
        // Encoder wheel-speed balancing
        // ----------------------------------------------------

        int32_t step_a =
            current_count_a -
            previous_count_a;

        int32_t step_b =
            current_count_b -
            previous_count_b;

        previous_count_a =
            current_count_a;

        previous_count_b =
            current_count_b;

        float absolute_step_a =
            (float)AbsoluteInt64(
                step_a
            );

        float absolute_step_b =
            (float)AbsoluteInt64(
                step_b
            );

        /*
            Positive means Motor A moved farther than Motor B, so Motor B
            receives the encoder boost. Negative means the opposite.
        */
        float raw_balance_error =
            absolute_step_a -
            absolute_step_b;

        filtered_balance_error =
            (
                1.0f -
                ENCODER_BALANCE_FILTER
            ) *
            filtered_balance_error +
            ENCODER_BALANCE_FILTER *
            raw_balance_error;

        float encoder_correction =
            ENCODER_BALANCE_KP *
            filtered_balance_error;

        encoder_correction =
            ClampFloat(
                encoder_correction,
                -ENCODER_BALANCE_MAX_CORRECTION,
                ENCODER_BALANCE_MAX_CORRECTION
            );

        // ----------------------------------------------------
        // IMU PID heading correction
        // ----------------------------------------------------

        float current_power_up_angle;
        float current_gyro_z;

        portENTER_CRITICAL(
            &motion_state_mux
        );

        current_power_up_angle =
            continuous_power_up_angle_deg;

        current_gyro_z =
            continuous_gyro_z_dps;

        portEXIT_CRITICAL(
            &motion_state_mux
        );

        float relative_heading =
            current_power_up_angle -
            distance_start_angle;

        float heading_error =
            0.0f -
            relative_heading;

        if (!isfinite(relative_heading) ||
            !isfinite(heading_error) ||
            !isfinite(current_gyro_z))
        {
            MotionControl_Stop();

            autonomous_state =
                MOTION_AUTONOMOUS_FAILED;

            Serial.println(
                "Distance failed: invalid IMU value."
            );

            return 0;
        }

        if (AbsoluteFloat(relative_heading) >
            STRAIGHT_MAX_SAFE_ERROR_DEG)
        {
            MotionControl_Stop();

            autonomous_state =
                MOTION_AUTONOMOUS_FAILED;

            Serial.println(
                "Distance failed: heading safety limit."
            );

            return 0;
        }

        float heading_p = 0.0f;
        float heading_i = 0.0f;
        float heading_d = 0.0f;
        float requested_heading_correction = 0.0f;

        if (AbsoluteFloat(heading_error) <=
                STRAIGHT_HEADING_DEADBAND_DEG &&
            AbsoluteFloat(current_gyro_z) <=
                STRAIGHT_STILL_GYRO_DPS)
        {
            PID_Reset(
                &distance_heading_pid
            );

            requested_heading_correction =
                0.0f;
        }
        else
        {
            requested_heading_correction =
                PID_Update(
                    &distance_heading_pid,
                    0.0f,
                    relative_heading
                );

            distance_heading_pid.integrator =
                ClampFloat(
                    distance_heading_pid.integrator,
                    -STRAIGHT_INTEGRAL_LIMIT,
                    STRAIGHT_INTEGRAL_LIMIT
                );

            heading_p =
                STRAIGHT_HEADING_KP *
                heading_error;

            heading_i =
                distance_heading_pid.integrator;

            heading_d =
                STRAIGHT_HEADING_KD *
                distance_heading_pid.differentiator;

            requested_heading_correction =
                ClampFloat(
                    heading_p +
                    heading_i +
                    heading_d,
                    -STRAIGHT_CORRECTION_LIMIT,
                    STRAIGHT_CORRECTION_LIMIT
                );
        }

        applied_heading_correction =
            MoveToward(
                applied_heading_correction,
                requested_heading_correction,
                STRAIGHT_CORRECTION_SLEW
            );

        // ----------------------------------------------------
        // Combine base, IMU PID and encoder balancing
        // ----------------------------------------------------

        float remaining_ratio =
            remaining_distance_m /
            target_distance_abs_m;

        float base_power =
            speed_percent;

        if (remaining_ratio <=
            AUTONOMOUS_SLOW_ZONE_RATIO)
        {
            /*
                Slow down near the requested distance, but never below the
                confirmed 80% movement threshold.
            */
            float slow_fraction =
                remaining_ratio /
                AUTONOMOUS_SLOW_ZONE_RATIO;

            base_power =
                AUTONOMOUS_MIN_DRIVE_POWER +
                (
                    speed_percent -
                    AUTONOMOUS_MIN_DRIVE_POWER
                ) *
                ClampFloat(
                    slow_fraction,
                    0.0f,
                    1.0f
                );
        }

        float motor_a_power;
        float motor_b_power;

        if (direction > 0)
        {
            motor_a_power =
                base_power -
                applied_heading_correction;

            motor_b_power =
                base_power +
                applied_heading_correction;
        }
        else
        {
            /*
                Steering response reverses while driving backward.
            */
            motor_a_power =
                base_power +
                applied_heading_correction;

            motor_b_power =
                base_power -
                applied_heading_correction;
        }

        /*
            Symmetric encoder correction:

            Positive correction means Motor A moved farther, so reduce A
            and boost B. Negative correction does the opposite.

            Splitting the correction between both motors is more effective
            when the slower wheel is already close to the 100% limit.
            MotionControl_SetStraightPowers applies the final 80%-100%
            safety clamp and the fixed right-wheel friction trim.
        */
        motor_a_power -=
            encoder_correction * 0.5f;

        motor_b_power +=
            encoder_correction * 0.5f;

        MotionControl_SetStraightPowers(
            direction,
            motor_a_power,
            motor_b_power
        );

        portENTER_CRITICAL(
            &motion_state_mux
        );

        straight_relative_heading_deg =
            relative_heading;

        straight_heading_error_deg =
            heading_error;

        straight_p_term =
            heading_p;

        straight_i_term =
            heading_i;

        straight_d_term =
            heading_d;

        straight_requested_correction =
            requested_heading_correction;

        straight_applied_correction =
            applied_heading_correction;

        portEXIT_CRITICAL(
            &motion_state_mux
        );

        MotionControl_UpdateDebug(
            0.0f,
            relative_heading,
            heading_error
        );

        if (millis() -
                last_print_time >=
            500UL)
        {
            last_print_time =
                millis();

            Serial.print(
                "Distance/heading/counts/P/I/D/PID/encoder/power A-B: "
            );

            Serial.print(
                travelled_distance_m,
                3
            );

            Serial.print(" m / ");

            Serial.print(
                relative_heading,
                2
            );

            Serial.print(" deg / ");

            Serial.print(
                (long)total_delta_a
            );

            Serial.print(" / ");

            Serial.print(
                (long)total_delta_b
            );

            Serial.print(" / ");

            Serial.print(
                heading_p,
                2
            );

            Serial.print(" / ");

            Serial.print(
                heading_i,
                2
            );

            Serial.print(" / ");

            Serial.print(
                heading_d,
                2
            );

            Serial.print(" / ");

            Serial.print(
                applied_heading_correction,
                2
            );

            Serial.print(" / ");

            Serial.print(
                encoder_correction,
                2
            );

            Serial.print(" / ");

            Serial.print(
                motor_a_power,
                1
            );

            Serial.print(" / ");

            Serial.println(
                motor_b_power,
                1
            );
        }

        unsigned long control_start =
            millis();

        while (millis() -
                   control_start <
               AUTONOMOUS_CONTROL_INTERVAL_MS)
        {
            MotionControl_Service();

            if (stop_requested)
            {
                MotionControl_Stop();

                autonomous_state =
                    MOTION_AUTONOMOUS_STOPPED;

                return 0;
            }

            delay(1);
        }
    }

    MotionControl_Stop();

    autonomous_state =
        MOTION_AUTONOMOUS_FAILED;

    Serial.println(
        "Distance failed: timeout."
    );

    return 0;
}

// ============================================================
// Main autonomous function
// ============================================================

int MotionControl_AutonomousMove(
    float target_angle_deg,
    float target_distance_m,
    float speed_percent)
{
    stop_requested = 0;

    if (!isfinite(target_angle_deg) ||
        !isfinite(target_distance_m) ||
        !isfinite(speed_percent))
    {
        MotionControl_Stop();

        autonomous_state =
            MOTION_AUTONOMOUS_FAILED;

        Serial.println(
            "Autonomous command rejected: invalid parameter."
        );

        return 0;
    }

    if (AbsoluteFloat(target_distance_m) >
        AUTONOMOUS_MAX_ABS_DISTANCE_M)
    {
        MotionControl_Stop();

        autonomous_state =
            MOTION_AUTONOMOUS_FAILED;

        Serial.println(
            "Autonomous command rejected: distance safety limit."
        );

        return 0;
    }

    /*
        Clear the previous command's web values.
    */
    MotionControl_UpdateDebug(
        target_angle_deg,
        0.0f,
        target_angle_deg
    );

    MotionControl_UpdateDistanceDebug(
        target_distance_m,
        0.0f,
        target_distance_m
    );

    Serial.println();
    Serial.println(
        "===== AUTONOMOUS COMMAND START ====="
    );

    if (AbsoluteFloat(target_angle_deg) >
        TURN_TOLERANCE_DEG)
    {
        autonomous_state =
            MOTION_AUTONOMOUS_TURNING;

        if (!MotionControl_TurnAngle(
                target_angle_deg))
        {
            MotionControl_Stop();

            autonomous_state =
                stop_requested
                    ? MOTION_AUTONOMOUS_STOPPED
                    : MOTION_AUTONOMOUS_FAILED;

            return 0;
        }
    }
    else
    {
        /*
            No turn is performed. The actual turned angle remains zero.
        */
        MotionControl_UpdateDebug(
            target_angle_deg,
            0.0f,
            target_angle_deg
        );
    }

    if (stop_requested)
    {
        MotionControl_Stop();

        autonomous_state =
            MOTION_AUTONOMOUS_STOPPED;

        return 0;
    }

    if (AbsoluteFloat(target_distance_m) >=
        AUTONOMOUS_ZERO_DISTANCE_M)
    {
        if (!MotionControl_MoveDistance(
                target_distance_m,
                speed_percent))
        {
            MotionControl_Stop();
            return 0;
        }
    }

    MotionControl_Stop();

    autonomous_state =
        MOTION_AUTONOMOUS_COMPLETE;

    Serial.println(
        "===== AUTONOMOUS COMMAND COMPLETE ====="
    );

    return 1;
}


int MotionControl_MoveTo(
    float target_angle_deg,
    float target_distance_m)
{
    /*
        Use the centre of the confirmed 80%-100% motor range.
    */
    return MotionControl_AutonomousMove(
        target_angle_deg,
        target_distance_m,
        90.0f
    );
}