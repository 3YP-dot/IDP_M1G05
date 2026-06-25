#include "cmd_vel_pid_receiver.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "motor.h"
#include "encoder.h"
#include "motion_control.h"

#define CMD_TIMEOUT_MS                  400UL

#define CONTROL_INTERVAL_MS              20UL
#define CONTROL_DT_SECONDS             0.020f

#define COUNTS_PER_REVOLUTION        1056.0f
#define WHEEL_DIAMETER_M              0.060f
#define DISTANCE_CALIBRATION          0.8701f

#define WHEEL_BASE_M                  0.160f

#define MAX_LINEAR_MPS                0.15f
#define MAX_ANGULAR_RPS               0.80f
#define MAX_WHEEL_SPEED_MPS           0.25f

/*
    Motor direction mapping:

    Robot forward:
        Motor A = negative
        Motor B = positive

    Assumption:
        Motor A = right wheel
        Motor B = left wheel
*/
#define MOTOR_A_FROM_RIGHT_WHEEL_SIGN   -1.0f
#define MOTOR_B_FROM_LEFT_WHEEL_SIGN     1.0f

/*
    Encoder direction mapping.

    If /cmdvel shows actual speed negative when the wheel is physically
    moving forward, flip that wheel sign.
*/
#define ENCODER_A_FORWARD_SIGN           1.0f
#define ENCODER_B_FORWARD_SIGN          -1.0f

/*
    Feed-forward + PID tuning.
*/
#define STATIC_FRICTION_PERCENT          80.0f
#define FEEDFORWARD_RANGE_PERCENT        20.0f
#define MAX_MOTOR_PERCENT               100.0f
#define MIN_NONZERO_OUTPUT_PERCENT       82.0f

#define WHEEL_PID_KP                    120.0f
#define WHEEL_PID_KI                     50.0f
#define WHEEL_PID_KD                      0.0f

#define WHEEL_PID_INTEGRAL_LIMIT_PERCENT 20.0f
/* Output slew removed: non-zero command jumps immediately to minimum 80%. */

#define TARGET_DEADBAND_MPS             0.006f

#define SERIAL_LINE_BUFFER_SIZE 160

static WiFiUDP cmd_vel_udp;

static TaskHandle_t cmd_vel_task_handle = NULL;
static TaskHandle_t turn360_task_handle = NULL;

static volatile int receiver_running = 0;
static volatile int direct_drive_active = 0;
static volatile int turn360_active = 0;

static portMUX_TYPE cmd_vel_mux =
    portMUX_INITIALIZER_UNLOCKED;

static float target_linear_mps = 0.0f;
static float target_angular_rps = 0.0f;

static unsigned long last_packet_ms = 0UL;

static uint32_t packet_count = 0;
static uint32_t stop_count = 0;
static uint32_t bad_packet_count = 0;

static char last_packet_text[160] = "none";

static char serial_line_buffer[SERIAL_LINE_BUFFER_SIZE];
static size_t serial_line_buffer_len = 0;
static bool serial_discarding = false;

static float target_left_mps = 0.0f;
static float target_right_mps = 0.0f;

static float actual_left_mps = 0.0f;
static float actual_right_mps = 0.0f;

static float left_integral_percent = 0.0f;
static float right_integral_percent = 0.0f;

static float previous_left_error = 0.0f;
static float previous_right_error = 0.0f;

static float left_output_percent = 0.0f;
static float right_output_percent = 0.0f;

static float motor_a_output_percent = 0.0f;
static float motor_b_output_percent = 0.0f;

static int32_t previous_count_a = 0;
static int32_t previous_count_b = 0;

static int encoder_reference_ready = 0;

static void ParsePacket(char *packet);

static void HandleSerialInput(void)
{
    while (Serial.available() > 0)
    {
        int incoming = Serial.read();

        if (incoming < 0)
        {
            continue;
        }

        if (incoming == '\r')
        {
            continue;
        }

        if (incoming == '\n')
        {
            if (serial_discarding)
            {
                serial_discarding = false;
                serial_line_buffer_len = 0;
                continue;
            }

            if (serial_line_buffer_len == 0)
            {
                continue;
            }

            serial_line_buffer[serial_line_buffer_len] = '\0';
            ParsePacket(serial_line_buffer);
            serial_line_buffer_len = 0;
            continue;
        }

        if (serial_discarding)
        {
            continue;
        }

        if (serial_line_buffer_len + 1 >= SERIAL_LINE_BUFFER_SIZE)
        {
            serial_discarding = true;
            serial_line_buffer_len = 0;

            portENTER_CRITICAL(&cmd_vel_mux);
            bad_packet_count++;
            portEXIT_CRITICAL(&cmd_vel_mux);
            continue;
        }

        serial_line_buffer[serial_line_buffer_len++] = (char)incoming;
    }
}

static float ClampFloat(
    float value,
    float minimum_value,
    float maximum_value)
{
    if (value < minimum_value)
    {
        return minimum_value;
    }

    if (value > maximum_value)
    {
        return maximum_value;
    }

    return value;
}

static float AbsFloat(float value)
{
    return value >= 0.0f ? value : -value;
}

static float SignFloat(float value)
{
    return value >= 0.0f ? 1.0f : -1.0f;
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

static float WheelMetersPerCount(void)
{
    float wheel_circumference_m =
        PI *
        WHEEL_DIAMETER_M *
        DISTANCE_CALIBRATION;

    return wheel_circumference_m /
        COUNTS_PER_REVOLUTION;
}

static void ResetPidAndOutputs(void)
{
    left_integral_percent = 0.0f;
    right_integral_percent = 0.0f;

    previous_left_error = 0.0f;
    previous_right_error = 0.0f;

    left_output_percent = 0.0f;
    right_output_percent = 0.0f;

    motor_a_output_percent = 0.0f;
    motor_b_output_percent = 0.0f;

    target_left_mps = 0.0f;
    target_right_mps = 0.0f;

    actual_left_mps = 0.0f;
    actual_right_mps = 0.0f;
}

static void StopDirectDriveInternal(void)
{
    direct_drive_active = 0;

    ResetPidAndOutputs();

    MotorPWM_StopAll();
}

static void CopyLastPacketText(const char *packet)
{
    portENTER_CRITICAL(&cmd_vel_mux);

    if (packet != NULL)
    {
        strncpy(
            last_packet_text,
            packet,
            sizeof(last_packet_text) - 1
        );

        last_packet_text[
            sizeof(last_packet_text) - 1
        ] = '\0';
    }

    packet_count++;
    last_packet_ms = millis();

    portEXIT_CRITICAL(&cmd_vel_mux);
}

static void SetTargetVelocity(
    float linear_mps,
    float angular_rps)
{
    linear_mps =
        ClampFloat(
            linear_mps,
            -MAX_LINEAR_MPS,
            MAX_LINEAR_MPS
        );

    angular_rps =
        ClampFloat(
            angular_rps,
            -MAX_ANGULAR_RPS,
            MAX_ANGULAR_RPS
        );

    portENTER_CRITICAL(&cmd_vel_mux);

    target_linear_mps =
        linear_mps;

    target_angular_rps =
        angular_rps;

    last_packet_ms =
        millis();

    portEXIT_CRITICAL(&cmd_vel_mux);
}

static float ComputeWheelPidOutput(
    float target_mps,
    float actual_mps,
    float *integral_percent,
    float *previous_error,
    float previous_output_percent)
{
    if (AbsFloat(target_mps) < TARGET_DEADBAND_MPS)
    {
        *integral_percent = 0.0f;
        *previous_error = 0.0f;
        return 0.0f;
    }

    float target_abs =
        AbsFloat(target_mps);

    float target_sign =
        SignFloat(target_mps);

    float feedforward =
        target_sign *
        (
            STATIC_FRICTION_PERCENT +
            ClampFloat(
                target_abs / MAX_WHEEL_SPEED_MPS,
                0.0f,
                1.0f
            ) *
            FEEDFORWARD_RANGE_PERCENT
        );

    float error =
        target_mps -
        actual_mps;

    *integral_percent +=
        WHEEL_PID_KI *
        error *
        CONTROL_DT_SECONDS;

    *integral_percent =
        ClampFloat(
            *integral_percent,
            -WHEEL_PID_INTEGRAL_LIMIT_PERCENT,
            WHEEL_PID_INTEGRAL_LIMIT_PERCENT
        );

    float derivative =
        (
            error -
            *previous_error
        ) /
        CONTROL_DT_SECONDS;

    *previous_error =
        error;

    float pid =
        WHEEL_PID_KP *
        error +
        *integral_percent +
        WHEEL_PID_KD *
        derivative;

    float requested_output =
        feedforward +
        pid;

    requested_output =
        ClampFloat(
            requested_output,
            -MAX_MOTOR_PERCENT,
            MAX_MOTOR_PERCENT
        );

    if (AbsFloat(requested_output) <
        MIN_NONZERO_OUTPUT_PERCENT)
    {
        requested_output =
            target_sign *
            MIN_NONZERO_OUTPUT_PERCENT;
    }

    /*
        Output slew removed.
        The robot cannot physically move below about 80%, so once the
        PID/feed-forward requests any non-zero output, command it directly.
        The output is still clamped by MAX_MOTOR_PERCENT above.
    */
    (void)previous_output_percent;

    return requested_output;
}

static void ReadEncoderSpeeds(void)
{
    int32_t current_count_a =
        Encoder_GetCount(
            ENCODER_MOTOR_A
        );

    int32_t current_count_b =
        Encoder_GetCount(
            ENCODER_MOTOR_B
        );

    if (!encoder_reference_ready)
    {
        previous_count_a =
            current_count_a;

        previous_count_b =
            current_count_b;

        encoder_reference_ready = 1;

        actual_left_mps = 0.0f;
        actual_right_mps = 0.0f;

        return;
    }

    int32_t delta_a =
        current_count_a -
        previous_count_a;

    int32_t delta_b =
        current_count_b -
        previous_count_b;

    previous_count_a =
        current_count_a;

    previous_count_b =
        current_count_b;

    float metres_per_count =
        WheelMetersPerCount();

    float motor_a_mps =
        ((float)delta_a) *
        metres_per_count /
        CONTROL_DT_SECONDS;

    float motor_b_mps =
        ((float)delta_b) *
        metres_per_count /
        CONTROL_DT_SECONDS;

    actual_right_mps =
        ENCODER_A_FORWARD_SIGN *
        motor_a_mps;

    actual_left_mps =
        ENCODER_B_FORWARD_SIGN *
        motor_b_mps;
}

static void ApplyMotorOutputs(void)
{
    motor_a_output_percent =
        MOTOR_A_FROM_RIGHT_WHEEL_SIGN *
        right_output_percent;

    motor_b_output_percent =
        MOTOR_B_FROM_LEFT_WHEEL_SIGN *
        left_output_percent;

    motor_a_output_percent =
        ClampFloat(
            motor_a_output_percent,
            -MAX_MOTOR_PERCENT,
            MAX_MOTOR_PERCENT
        );

    motor_b_output_percent =
        ClampFloat(
            motor_b_output_percent,
            -MAX_MOTOR_PERCENT,
            MAX_MOTOR_PERCENT
        );

    MotorPWM_SetPercent(
        MOTORA,
        motor_a_output_percent
    );

    MotorPWM_SetPercent(
        MOTORB,
        motor_b_output_percent
    );
}

static void ControlStep(void)
{
    if (turn360_active)
    {
        return;
    }

    float local_linear_mps;
    float local_angular_rps;
    unsigned long local_last_packet_ms;

    portENTER_CRITICAL(&cmd_vel_mux);

    local_linear_mps =
        target_linear_mps;

    local_angular_rps =
        target_angular_rps;

    local_last_packet_ms =
        last_packet_ms;

    portEXIT_CRITICAL(&cmd_vel_mux);

    if (local_last_packet_ms == 0UL ||
        millis() - local_last_packet_ms >
            CMD_TIMEOUT_MS)
    {
        if (direct_drive_active)
        {
            portENTER_CRITICAL(&cmd_vel_mux);

            stop_count++;

            strncpy(
                last_packet_text,
                "TIMEOUT STOP",
                sizeof(last_packet_text) - 1
            );

            last_packet_text[
                sizeof(last_packet_text) - 1
            ] = '\0';

            target_linear_mps = 0.0f;
            target_angular_rps = 0.0f;

            portEXIT_CRITICAL(&cmd_vel_mux);
        }

        StopDirectDriveInternal();

        encoder_reference_ready = 0;
        ReadEncoderSpeeds();

        return;
    }

    target_left_mps =
        local_linear_mps -
        local_angular_rps *
        (WHEEL_BASE_M * 0.5f);

    target_right_mps =
        local_linear_mps +
        local_angular_rps *
        (WHEEL_BASE_M * 0.5f);

    target_left_mps =
        ClampFloat(
            target_left_mps,
            -MAX_WHEEL_SPEED_MPS,
            MAX_WHEEL_SPEED_MPS
        );

    target_right_mps =
        ClampFloat(
            target_right_mps,
            -MAX_WHEEL_SPEED_MPS,
            MAX_WHEEL_SPEED_MPS
        );

    if (AbsFloat(target_left_mps) < TARGET_DEADBAND_MPS &&
        AbsFloat(target_right_mps) < TARGET_DEADBAND_MPS)
    {
        StopDirectDriveInternal();
        return;
    }

    if (!direct_drive_active)
    {
        MotionControl_RequestStop();

        ResetPidAndOutputs();

        encoder_reference_ready = 0;

        direct_drive_active = 1;
    }

    ReadEncoderSpeeds();

    left_output_percent =
        ComputeWheelPidOutput(
            target_left_mps,
            actual_left_mps,
            &left_integral_percent,
            &previous_left_error,
            left_output_percent
        );

    right_output_percent =
        ComputeWheelPidOutput(
            target_right_mps,
            actual_right_mps,
            &right_integral_percent,
            &previous_right_error,
            right_output_percent
        );

    ApplyMotorOutputs();
}

static void Turn360Task(void *parameter)
{
    (void)parameter;

    turn360_active = 1;

    StopDirectDriveInternal();

    Serial.println("CMD_VEL receiver: TURN360 started.");

    int result =
        MotionControl_Turn360();

    MotionControl_Stop();

    Serial.print("CMD_VEL receiver: TURN360 result: ");
    Serial.println(result ? "SUCCESS" : "FAILED");

    turn360_active = 0;
    turn360_task_handle = NULL;

    vTaskDelete(NULL);
}

static void StartTurn360Command(void)
{
    if (turn360_active)
    {
        Serial.println("TURN360 ignored: already active.");
        return;
    }

    portENTER_CRITICAL(&cmd_vel_mux);

    target_linear_mps = 0.0f;
    target_angular_rps = 0.0f;

    portEXIT_CRITICAL(&cmd_vel_mux);

    StopDirectDriveInternal();

    BaseType_t result =
        xTaskCreatePinnedToCore(
            Turn360Task,
            "turn360_task",
            8192,
            NULL,
            2,
            &turn360_task_handle,
            1
        );

    if (result != pdPASS)
    {
        turn360_active = 0;
        turn360_task_handle = NULL;
        Serial.println("TURN360 failed: task creation failed.");
    }
}

static void ParsePacket(char *packet)
{
    if (packet == NULL)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    CopyLastPacketText(packet);

    if (strncmp(packet, "STOP", 4) == 0)
    {
        portENTER_CRITICAL(&cmd_vel_mux);

        stop_count++;
        target_linear_mps = 0.0f;
        target_angular_rps = 0.0f;

        portEXIT_CRITICAL(&cmd_vel_mux);

        MotionControl_RequestStop();
        StopDirectDriveInternal();

        return;
    }

    if (strncmp(packet, "TURN360", 7) == 0)
    {
        StartTurn360Command();
        return;
    }

    if (strncmp(packet, "CMD_VEL", 7) != 0)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    char *save_ptr = NULL;

    char *token =
        strtok_r(packet, ",", &save_ptr);

    if (token == NULL)
    {
        return;
    }

    token = strtok_r(NULL, ",", &save_ptr);

    if (token == NULL)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    token = strtok_r(NULL, ",", &save_ptr);

    if (token == NULL)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    token = strtok_r(NULL, ",", &save_ptr);

    if (token == NULL)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    float linear_mps =
        atof(token);

    token = strtok_r(NULL, ",", &save_ptr);

    if (token == NULL)
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    float angular_rps =
        atof(token);

    if (!isfinite(linear_mps) ||
        !isfinite(angular_rps))
    {
        portENTER_CRITICAL(&cmd_vel_mux);
        bad_packet_count++;
        portEXIT_CRITICAL(&cmd_vel_mux);
        return;
    }

    SetTargetVelocity(
        linear_mps,
        angular_rps
    );
}

static void CmdVelPidReceiverTask(void *parameter)
{
    (void)parameter;

    char packet[160];

    encoder_reference_ready = 0;

    for (;;)
    {
        if (!receiver_running)
        {
            break;
        }

        HandleSerialInput();

        int packet_size =
            cmd_vel_udp.parsePacket();

        if (packet_size > 0)
        {
            int length =
                cmd_vel_udp.read(
                    packet,
                    sizeof(packet) - 1
                );

            if (length > 0)
            {
                packet[length] = '\0';

                ParsePacket(packet);
            }
            else
            {
                portENTER_CRITICAL(&cmd_vel_mux);
                bad_packet_count++;
                portEXIT_CRITICAL(&cmd_vel_mux);
            }
        }

        ControlStep();

        vTaskDelay(
            pdMS_TO_TICKS(CONTROL_INTERVAL_MS)
        );
    }

    StopDirectDriveInternal();

    if (WiFi.status() == WL_CONNECTED)
    {
        cmd_vel_udp.stop();
    }

    cmd_vel_task_handle = NULL;

    vTaskDelete(NULL);
}

int CmdVelPidReceiver_Init(uint16_t udp_port)
{
    if (receiver_running)
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            if (!cmd_vel_udp.begin(udp_port))
            {
            }
        }
        return 1;
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        cmd_vel_udp.begin(udp_port);
    }

    receiver_running = 1;

    last_packet_ms = 0UL;

    BaseType_t result =
        xTaskCreatePinnedToCore(
            CmdVelPidReceiverTask,
            "cmd_vel_pid_rx",
            6144,
            NULL,
            3,
            &cmd_vel_task_handle,
            0
        );

    if (result != pdPASS)
    {
        receiver_running = 0;
        if (WiFi.status() == WL_CONNECTED)
        {
            cmd_vel_udp.stop();
        }
        return 0;
    }

    return 1;
}

void CmdVelPidReceiver_EmergencyStop(void)
{
    portENTER_CRITICAL(&cmd_vel_mux);

    target_linear_mps = 0.0f;
    target_angular_rps = 0.0f;

    stop_count++;

    strncpy(
        last_packet_text,
        "WEB STOP",
        sizeof(last_packet_text) - 1
    );

    last_packet_text[
        sizeof(last_packet_text) - 1
    ] = '\0';

    portEXIT_CRITICAL(&cmd_vel_mux);

    MotionControl_RequestStop();
    StopDirectDriveInternal();
}

int CmdVelPidReceiver_IsRunning(void)
{
    return receiver_running;
}

int CmdVelPidReceiver_IsDirectDriveActive(void)
{
    return direct_drive_active || turn360_active;
}

String CmdVelPidReceiver_GetStatusText(void)
{
    uint32_t local_packet_count;
    uint32_t local_stop_count;
    uint32_t local_bad_packet_count;

    unsigned long local_last_packet_ms;

    float local_target_linear;
    float local_target_angular;

    char local_packet_text[160];

    portENTER_CRITICAL(&cmd_vel_mux);

    local_packet_count = packet_count;
    local_stop_count = stop_count;
    local_bad_packet_count = bad_packet_count;
    local_last_packet_ms = last_packet_ms;
    local_target_linear = target_linear_mps;
    local_target_angular = target_angular_rps;

    strncpy(
        local_packet_text,
        last_packet_text,
        sizeof(local_packet_text) - 1
    );

    local_packet_text[
        sizeof(local_packet_text) - 1
    ] = '\0';

    portEXIT_CRITICAL(&cmd_vel_mux);

    unsigned long age_ms =
        local_last_packet_ms == 0UL
            ? 0UL
            : millis() - local_last_packet_ms;

    String text;

    text.reserve(1200);

    text += "CMD_VEL PID receiver: ";
    text += receiver_running ? "RUNNING\n" : "NOT RUNNING\n";

    text += "Direct drive active: ";
    text += direct_drive_active ? "YES\n" : "NO\n";

    text += "TURN360 active: ";
    text += turn360_active ? "YES\n" : "NO\n";

    text += "\nPackets: ";
    text += String(local_packet_count);

    text += "\nStops: ";
    text += String(local_stop_count);

    text += "\nBad packets: ";
    text += String(local_bad_packet_count);

    text += "\nLast packet age ms: ";
    text += String(age_ms);

    text += "\nLast packet: ";
    text += local_packet_text;

    text += "\n\nTarget linear m/s: ";
    text += String(local_target_linear, 4);

    text += "\nTarget angular rad/s: ";
    text += String(local_target_angular, 4);

    text += "\nTarget left/right m/s: ";
    text += String(target_left_mps, 4);
    text += " / ";
    text += String(target_right_mps, 4);

    text += "\nActual left/right m/s: ";
    text += String(actual_left_mps, 4);
    text += " / ";
    text += String(actual_right_mps, 4);

    text += "\nWheel output left/right %: ";
    text += String(left_output_percent, 1);
    text += " / ";
    text += String(right_output_percent, 1);

    text += "\nMotor output A/B %: ";
    text += String(motor_a_output_percent, 1);
    text += " / ";
    text += String(motor_b_output_percent, 1);

    text += "\n\nTuning:";
    text += "\nSTATIC_FRICTION_PERCENT = ";
    text += String(STATIC_FRICTION_PERCENT, 1);

    text += "\nMAX_MOTOR_PERCENT = ";
    text += String(MAX_MOTOR_PERCENT, 1);

    text += "\nMIN_NONZERO_OUTPUT_PERCENT = ";
    text += String(MIN_NONZERO_OUTPUT_PERCENT, 1);

    text += "\nOUTPUT_SLEW = REMOVED";

    text += "\nWHEEL_PID_KP/KI/KD = ";
    text += String(WHEEL_PID_KP, 1);
    text += " / ";
    text += String(WHEEL_PID_KI, 1);
    text += " / ";
    text += String(WHEEL_PID_KD, 1);

    return text;
}