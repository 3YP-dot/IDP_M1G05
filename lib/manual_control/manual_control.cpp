#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>

#include "manual_control.h"
#include "motion_control.h"
#include "motor.h"
#include "encoder.h"
#include "control_page.h"

/*
    Encoder specification for your 1:48 motor:

    Manufacturer value:
        528 lines per output revolution

    The encoder library interrupts on channel A CHANGE:
        rising edge + falling edge

    Therefore:
        528 × 2 = 1056 counts/revolution
*/
#define ENCODER_COUNTS_PER_REVOLUTION 1056.0f

/*
    Change this to your actual wheel diameter.

    65 mm = 0.065 metres
*/
#define WHEEL_DIAMETER_M 0.065f

static WebServer server(80);

static float driveSpeed = 99.0f;
static float turnSpeed = 99.0f;

static unsigned long lastCommandTime = 0;

static const unsigned long COMMAND_TIMEOUT_MS = 700;

static String currentCommand = "stop";
static String previousCommand = "stop";

static TaskHandle_t manualControlTaskHandle = NULL;

static Encoder_Data_t motorAEncoder = {};
static Encoder_Data_t motorBEncoder = {};

/*
    Stop all robot motion.

    MotionControl_RequestStop() also allows a running
    PID 90-degree turn to be interrupted by STOP.
*/
static void Robot_Stop(void)
{
    MotionControl_RequestStop();
    currentCommand = "stop";
}

/*
    Manual left/right rotation.

    Based on your robot's motor orientation:

    Left:
        Motor A negative
        Motor B negative

    Right:
        Motor A positive
        Motor B positive
*/
static void Robot_Left(void)
{
    MotorPWM_SetPercent(MOTORA, -turnSpeed);
    MotorPWM_SetPercent(MOTORB, -turnSpeed);

    currentCommand = "left";
}

static void Robot_Right(void)
{
    MotorPWM_SetPercent(MOTORA, turnSpeed);
    MotorPWM_SetPercent(MOTORB, turnSpeed);

    currentCommand = "right";
}

/*
    This callback is used while MotionControl_TurnAngle()
    is running its blocking PID turn loop.

    It keeps these systems responsive:
    - phone web requests
    - STOP command
    - encoder speed/distance updates
    - webpage telemetry
*/
static void ManualControl_ServiceCallback(void)
{
    server.handleClient();

    Encoder_Update(
        &motorAEncoder,
        &motorBEncoder
    );
}

static void HandleRoot(void)
{
    /*
     * Prevent the phone browser from displaying an older cached UI.
     */
    server.sendHeader(
        "Cache-Control",
        "no-store, no-cache, must-revalidate, max-age=0"
    );

    server.sendHeader(
        "Pragma",
        "no-cache"
    );

    server.sendHeader(
        "Expires",
        "0"
    );

    server.send_P(
        200,
        "text/html; charset=utf-8",
        INDEX_HTML
    );
}

/*
    Return combined IMU/PID and encoder telemetry.
*/
static void HandleData(void)
{
    /*
        Get the latest encoder measurement before
        creating the JSON response.
    */
    Encoder_Update(
        &motorAEncoder,
        &motorBEncoder
    );

    float target_angle = 0.0f;
    float current_angle = 0.0f;
    float error_angle = 0.0f;

    MotionControl_GetDebug(
        &target_angle,
        &current_angle,
        &error_angle
    );

    /*
        Use absolute values for displayed speed.

        One motor may have negative encoder direction
        because the motors are physically mirrored.
    */
    float speed_a =
        fabsf(motorAEncoder.wheel_speed_mps);

    float speed_b =
        fabsf(motorBEncoder.wheel_speed_mps);

    float rpm_a =
        fabsf(motorAEncoder.rpm);

    float rpm_b =
        fabsf(motorBEncoder.rpm);

    float average_speed =
        (speed_a + speed_b) / 2.0f;

    /*
        Average of both wheel travel distances.

        This is wheel travel, not yet true X/Y robot
        displacement.
    */
    float travel_distance =
        (motorAEncoder.travel_distance_m +
         motorBEncoder.travel_distance_m) /
        2.0f;

    String json;
    json.reserve(400);

    json = "{";

    json += "\"command\":\"";
    json += currentCommand;
    json += "\",";

    /*
        IMU/PID information
    */
    json += "\"target\":";
    json += String(target_angle, 2);
    json += ",";

    json += "\"current\":";
    json += String(current_angle, 2);
    json += ",";

    json += "\"error\":";
    json += String(error_angle, 2);
    json += ",";

    /*
        Encoder information
    */
    json += "\"rpmA\":";
    json += String(rpm_a, 2);
    json += ",";

    json += "\"rpmB\":";
    json += String(rpm_b, 2);
    json += ",";

    json += "\"speedA\":";
    json += String(speed_a, 4);
    json += ",";

    json += "\"speedB\":";
    json += String(speed_b, 4);
    json += ",";

    json += "\"averageSpeed\":";
    json += String(average_speed, 4);
    json += ",";

    json += "\"travelDistance\":";
    json += String(travel_distance, 4);
    json += ",";

    json += "\"countA\":";
    json += String(motorAEncoder.count);
    json += ",";

    json += "\"countB\":";
    json += String(motorBEncoder.count);

    json += "}";

    server.send(
        200,
        "application/json",
        json
    );
}

static void HandleResetDistance(void)
{
    Encoder_ResetAll();

    motorAEncoder = {};
    motorBEncoder = {};

    Serial.println("Encoder distance reset");

    server.send(
        200,
        "text/plain",
        "Travel distance reset"
    );
}

static void HandleCommand(void)
{
    if (!server.hasArg("move"))
    {
        server.send(
            400,
            "text/plain",
            "Missing move command"
        );

        return;
    }

    String move = server.arg("move");

    lastCommandTime = millis();

    Serial.print("Received command: ");
    Serial.println(move);

    /*
        Forward and backward are handled repeatedly
        inside ManualControlTask so IMU correction can
        be continuously updated.
    */
    if (move == "forward")
    {
        currentCommand = "forward";
    }
    else if (move == "backward")
    {
        currentCommand = "backward";
    }

    /*
        Manual left/right are applied immediately.
    */
    else if (move == "left")
    {
        Robot_Left();
    }
    else if (move == "right")
    {
        Robot_Right();
    }

    /*
        One-touch IMU/PID 90-degree turns.
    */
    else if (move == "left90")
    {
        currentCommand = "left90";
    }
    else if (move == "right90")
    {
        currentCommand = "right90";
    }
    else if (move == "stop")
    {
        Robot_Stop();
    }
    else
    {
        server.send(
            400,
            "text/plain",
            "Unknown command"
        );

        return;
    }

    server.send(
        200,
        "text/plain",
        move
    );
}

static void HandleNotFound(void)
{
    server.send(
        404,
        "text/plain",
        "Not found"
    );
}

static void ManualControlTask(void *pvParameter)
{
    while (1)
    {
        /*
            Handle webpage requests.
        */
        server.handleClient();

        /*
            Update encoder RPM, speed and distance.

            Encoder_Update performs a new speed
            calculation every 100 ms.
        */
        Encoder_Update(
            &motorAEncoder,
            &motorBEncoder
        );

        /*
            When forward/backward starts, reset the
            relative IMU heading to zero.

            This makes the initial direction the target
            direction for straight driving.
        */
        if (currentCommand != previousCommand)
        {
            if (currentCommand == "forward" ||
                currentCommand == "backward")
            {
                MotionControl_ResetHeading();
            }

            previousCommand = currentCommand;
        }

        /*
            Forward/backward with IMU correction.
        */
        if (currentCommand == "forward")
        {
            MotionControl_MoveForwardCorrected(
                driveSpeed
            );
        }
        else if (currentCommand == "backward")
        {
            MotionControl_MoveBackwardCorrected(
                driveSpeed
            );
        }

        /*
            PID + IMU 90-degree turns.

            These functions block until:
            - target is reached
            - timeout occurs
            - user presses STOP

            ManualControl_ServiceCallback keeps the
            webpage and encoder running during the turn.
        */
        else if (currentCommand == "left90")
        {
            currentCommand = "busy_left90";

            Serial.println(
                "Starting PID left 90-degree turn"
            );

            int result =
                MotionControl_TurnLeft90();

            if (result)
            {
                Serial.println(
                    "Left 90-degree turn complete"
                );
            }
            else
            {
                Serial.println(
                    "Left 90-degree turn failed/stopped"
                );
            }

            Robot_Stop();
        }
        else if (currentCommand == "right90")
        {
            currentCommand = "busy_right90";

            Serial.println(
                "Starting PID right 90-degree turn"
            );

            int result =
                MotionControl_TurnRight90();

            if (result)
            {
                Serial.println(
                    "Right 90-degree turn complete"
                );
            }
            else
            {
                Serial.println(
                    "Right 90-degree turn failed/stopped"
                );
            }

            Robot_Stop();
        }

        /*
            Safety auto-stop applies only to manual
            hold-to-move commands.

            It must not interrupt an automatic
            90-degree PID turn.
        */
        if (currentCommand != "stop" &&
            currentCommand != "left90" &&
            currentCommand != "right90" &&
            currentCommand != "busy_left90" &&
            currentCommand != "busy_right90")
        {
            if (millis() - lastCommandTime >
                COMMAND_TIMEOUT_MS)
            {
                Serial.println(
                    "Command timeout. Auto stop."
                );

                Robot_Stop();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

int ManualControl_Init(const char *wifi_name,
                       const char *wifi_password,
                       int imu_sda_pin,
                       int imu_scl_pin)
{
    Serial.println(
        "Initializing manual WiFi control..."
    );

    /*
        MotionControl_Init initializes:
        - motor PWM
        - MPU9250 IMU
        - turn PID controller
    */
    if (!MotionControl_Init(
            imu_sda_pin,
            imu_scl_pin))
    {
        Serial.println(
            "MotionControl_Init FAILED"
        );

        return 0;
    }

    /*
        Initialize wheel encoders.

        CPR = 1056 for your current A-channel
        CHANGE counting method.
    */
    if (!Encoder_Init(
            ENCODER_COUNTS_PER_REVOLUTION,
            WHEEL_DIAMETER_M))
    {
        Serial.println("Encoder_Init FAILED");

        MotionControl_Stop();

        return 0;
    }

    /*
        Start with normal encoder direction.

        If one count goes in the wrong direction,
        change its value from 1 to -1.
    */
    Encoder_SetDirection(
        ENCODER_MOTOR_A,
        1
    );

    Encoder_SetDirection(
        ENCODER_MOTOR_B,
        1
    );

    Encoder_ResetAll();

    Robot_Stop();

    /*
        Start ESP32 WiFi access point.
    */
    WiFi.mode(WIFI_AP);
    delay(100);

    if (!WiFi.softAP(
            wifi_name,
            wifi_password))
    {
        Serial.println("WiFi.softAP FAILED");

        return 0;
    }

    IPAddress ip = WiFi.softAPIP();

    Serial.println();
    Serial.println("================================");
    Serial.println("SAR ROBOT CONTROL STARTED");
    Serial.println("================================");

    Serial.print("WiFi name: ");
    Serial.println(wifi_name);

    Serial.print("WiFi password: ");
    Serial.println(wifi_password);

    Serial.print("Open on phone: http://");
    Serial.println(ip);

    /*
        Webpage routes.
    */
    server.on(
        "/",
        HTTP_GET,
        HandleRoot
    );

    server.on(
        "/cmd",
        HTTP_GET,
        HandleCommand
    );

    server.on(
        "/data",
        HTTP_GET,
        HandleData
    );

    server.on(
        "/reset_distance",
        HTTP_GET,
        HandleResetDistance
    );

    server.onNotFound(HandleNotFound);

    server.begin();

    /*
        Keep web control and encoders active during
        blocking PID turns.
    */
    MotionControl_SetServiceCallback(
        ManualControl_ServiceCallback
    );

    BaseType_t task_result =
        xTaskCreatePinnedToCore(
            ManualControlTask,
            "ManualControlTask",
            6144,
            NULL,
            2,
            &manualControlTaskHandle,
            0
        );

    if (task_result != pdPASS)
    {
        Serial.println(
            "ManualControlTask creation FAILED"
        );

        Robot_Stop();
        WiFi.softAPdisconnect(true);

        return 0;
    }

    Serial.println("Web server started");

    return 1;
}

void ManualControl_SetDriveSpeed(
    float speed_percent)
{
    /*
        Your motors currently require relatively high
        PWM before they start moving.
    */
    if (speed_percent < 70.0f)
    {
        speed_percent = 70.0f;
    }

    if (speed_percent > 100.0f)
    {
        speed_percent = 100.0f;
    }

    driveSpeed = speed_percent;
}

void ManualControl_SetTurnSpeed(
    float speed_percent)
{
    if (speed_percent < 70.0f)
    {
        speed_percent = 70.0f;
    }

    if (speed_percent > 100.0f)
    {
        speed_percent = 100.0f;
    }

    turnSpeed = speed_percent;
}

void ManualControl_Stop(void)
{
    Robot_Stop();
}

void ManualControl_ResetDistance(void)
{
    Encoder_ResetAll();

    motorAEncoder = {};
    motorBEncoder = {};
}

String ManualControl_GetCurrentCommand(void)
{
    return currentCommand;
}