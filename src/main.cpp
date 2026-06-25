#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "motion_control.h"
#include "odometry_stream.h"
#include "cmd_vel_pid_receiver.h"

// ============================================================
// Pins
// ============================================================

#define IMU_SDA_PIN 11
#define IMU_SCL_PIN 12

// ============================================================
// Wi-Fi
// ============================================================

#define ROBOT_AP_NAME       "SAR_Angle_Distance"
#define ROBOT_AP_PASSWORD   "12345678"

// Limit AP users so the ESP32 web server does not become weak/laggy.
#define ROBOT_AP_CHANNEL         1
#define ROBOT_AP_HIDDEN          0
#define ROBOT_AP_MAX_CLIENTS     2

#define WIFI_STA_SSID       "No name's A34"
#define WIFI_STA_PASSWORD   "yeepeng1007"

#define WIFI_RETRY_INTERVAL_MS  5000UL

// ============================================================
// ROS2 / Raspberry Pi
// ============================================================

static const IPAddress RASPBERRY_PI_IP(10, 221, 48, 59);

#define ODOMETRY_UDP_PORT      5005
#define ODOMETRY_INTERVAL_MS   50UL

#define CMD_VEL_UDP_PORT       5007

// ============================================================
// Manual control
// ============================================================

#define MANUAL_DEFAULT_POWER_PERCENT  90.0f
#define MANUAL_MIN_POWER_PERCENT      80.0f
#define MANUAL_MAX_POWER_PERCENT     100.0f

#define MANUAL_DEFAULT_TURN_DEG       15.0f
#define MANUAL_MIN_TURN_DEG            1.0f
#define MANUAL_MAX_TURN_DEG           90.0f

// These functions exist in your motion_control.cpp.
// Keep these prototypes here in case your motion_control.h does not expose them.
int MotionControl_StartStraight(int direction, float speed_percent);
int MotionControl_TurnAngle(float target_angle_deg);

static WebServer server(80);

static TaskHandle_t web_server_task_handle = NULL;
static TaskHandle_t manual_turn_task_handle = NULL;

static QueueHandle_t manual_turn_queue = NULL;

static volatile bool motion_control_ready = false;
static volatile bool manual_straight_active = false;
static volatile bool manual_turn_active = false;

struct ManualTurnCommand
{
    float angle_deg;
};

// ============================================================
// Web page
// ============================================================

static const char CONTROL_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SAR Robot Manual Control</title>
<style>
body{font-family:Arial;background:#111;color:white;text-align:center;padding:14px}
.panel{max-width:560px;margin:12px auto;padding:16px;background:#222;border-radius:14px}
button{width:88%;min-height:60px;margin:8px;font-size:18px;border:0;border-radius:10px;color:white;background:#2f80ed}
.stop{background:#eb5757}.turn{background:#f2994a}.move{background:#27ae60}
input{width:85%;padding:10px;font-size:18px;text-align:center;border-radius:8px;border:0}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.grid button{width:100%;min-height:76px;margin:0}
.hide{visibility:hidden}
.status{text-align:left;white-space:pre-wrap;overflow-wrap:anywhere;font-family:monospace;font-size:13px}
.small{font-size:13px;color:#bbb;line-height:1.4}
a{color:#7ab7ff}
</style>
</head>
<body>
<h1>SAR Robot</h1>

<div class="panel">
<h2>Manual Website Control</h2>

<p class="small">
Forward and Backward are press-and-hold.<br>
Left and Right are one tap per angle step.<br>
For manual mode, stop Nav2/cmd_vel first.
</p>

<label>Power, 80 to 100</label><br>
<input id="speed" type="number" step="1" min="80" max="100" value="90"><br>

<label>Turn per tap, degrees</label><br>
<input id="angle" type="number" step="1" min="1" max="90" value="15"><br><br>

<div class="grid">
<div class="hide"></div>
<button class="move"
        onpointerdown="driveStart('forward')"
        onpointerup="driveStop()"
        onpointercancel="driveStop()"
        onpointerleave="driveStop()">▲<br>Forward</button>
<div class="hide"></div>

<button class="turn" onclick="turnStep('left')">◀<br>Left</button>
<button class="stop" onclick="emergencyStop()">STOP</button>
<button class="turn" onclick="turnStep('right')">▶<br>Right</button>

<div class="hide"></div>
<button class="move"
        onpointerdown="driveStart('backward')"
        onpointerup="driveStop()"
        onpointercancel="driveStop()"
        onpointerleave="driveStop()">▼<br>Backward</button>
<div class="hide"></div>
</div>
</div>

<div class="panel status" id="status">Loading status...</div>

<div class="panel small">
ROS2/Nav2 status page: <a href="/cmdvel">/cmdvel</a><br>
Raw robot status: <a href="/status">/status</a>
</div>

<script>
let driving = false;

function valueOf(id) {
  return document.getElementById(id).value;
}

async function post(path, values) {
  try {
    const r = await fetch(path, {
      method: "POST",
      headers: {"Content-Type":"application/x-www-form-urlencoded"},
      body: new URLSearchParams(values)
    });

    const text = await r.text();

    if (!r.ok) {
      document.getElementById("status").textContent = text;
    }

    return r.ok;
  } catch(e) {
    document.getElementById("status").textContent = "Robot not reachable.";
    return false;
  }
}

async function driveStart(direction) {
  if (driving) return;
  driving = true;

  await post("/drive", {
    direction: direction,
    speed: valueOf("speed")
  });
}

async function driveStop() {
  if (!driving) return;
  driving = false;

  await post("/stop", {});
}

async function turnStep(direction) {
  await post("/turn", {
    direction: direction,
    angle: valueOf("angle")
  });
}

async function emergencyStop() {
  driving = false;
  await post("/stop", {});
}

async function updateStatus() {
  try {
    const r = await fetch("/status");
    const d = await r.json();

    let warning = "";

    if (d.cmd_vel_direct_drive) {
      warning = "\n\nWARNING: ROS2/Nav2 direct drive is active. Manual buttons are blocked until cmd_vel stops or STOP is pressed.";
    }

    document.getElementById("status").textContent =
      "ROBOT STATUS" +
      "\nMotion ready: " + d.motion_ready +
      "\nManual straight active: " + d.manual_straight_active +
      "\nManual turn active: " + d.manual_turn_active +
      "\nIMU ready: " + d.imu_ready +
      "\nOdometry stream: " + d.odometry_stream +
      "\nCMD_VEL PID receiver: " + d.cmd_vel_pid_receiver +
      "\nCMD_VEL direct drive: " + d.cmd_vel_direct_drive +
      "\n\nHeading: " + d.power_up_angle_deg + " deg" +
      "\nRelative heading: " + d.relative_heading_deg + " deg" +
      "\nHeading error: " + d.heading_error_deg + " deg" +
      "\nMotor A/B: " + d.motor_a_percent + " / " + d.motor_b_percent +
      "\n\nStation IP: " + d.station_ip +
      "\nAP IP: " + d.ap_ip +
      "\nAP users: " + d.ap_clients +
      "\nPi IP: " + d.pi_ip +
      warning;
  } catch(e) {
    document.getElementById("status").textContent = "Status failed.";
  }
}

// Slower status update to protect ESP32 when many people connect.
setInterval(updateStatus, 2000);
updateStatus();
</script>
</body>
</html>
)HTML";

// ============================================================
// Helpers
// ============================================================

static float ClampFloat(float value, float minimum_value, float maximum_value)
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

static bool ReadFloatArgument(
    const char *argument_name,
    float minimum_value,
    float maximum_value,
    float *result)
{
    if (argument_name == NULL ||
        result == NULL ||
        !server.hasArg(argument_name))
    {
        return false;
    }

    String text = server.arg(argument_name);

    if (text.length() == 0)
    {
        return false;
    }

    float value = text.toFloat();

    if (!isfinite(value) ||
        value < minimum_value ||
        value > maximum_value)
    {
        return false;
    }

    *result = value;

    return true;
}

static bool ManualControlAllowed(void)
{
    if (!motion_control_ready)
    {
        return false;
    }

    if (CmdVelPidReceiver_IsDirectDriveActive())
    {
        return false;
    }

    return true;
}

// ============================================================
// HTTP handlers
// ============================================================

static void HandleRoot(void)
{
    server.send_P(200, "text/html", CONTROL_PAGE);
}

static void HandleDrive(void)
{
    if (!ManualControlAllowed())
    {
        server.send(
            409,
            "text/plain",
            "Manual drive rejected. Motion is not ready or ROS2/Nav2 cmd_vel direct drive is active. Stop Nav2 or press STOP first."
        );
        return;
    }

    if (manual_turn_active)
    {
        server.send(409, "text/plain", "Manual turn is active. Wait or press STOP.");
        return;
    }

    if (!server.hasArg("direction"))
    {
        server.send(400, "text/plain", "Missing direction.");
        return;
    }

    float speed_percent = MANUAL_DEFAULT_POWER_PERCENT;

    if (!ReadFloatArgument(
            "speed",
            MANUAL_MIN_POWER_PERCENT,
            MANUAL_MAX_POWER_PERCENT,
            &speed_percent))
    {
        server.send(400, "text/plain", "Power must be 80% to 100%.");
        return;
    }

    String direction = server.arg("direction");

    int drive_direction = 0;

    if (direction == "forward")
    {
        drive_direction = 1;
    }
    else if (direction == "backward")
    {
        drive_direction = -1;
    }
    else
    {
        server.send(400, "text/plain", "Direction must be forward or backward.");
        return;
    }

    CmdVelPidReceiver_EmergencyStop();
    MotionControl_RequestStop();

    delay(20);

    int result = MotionControl_StartStraight(
        drive_direction,
        speed_percent
    );

    if (!result)
    {
        manual_straight_active = false;
        server.send(500, "text/plain", "Straight manual drive failed. Check IMU ready status.");
        return;
    }

    manual_straight_active = true;

    server.send(202, "text/plain", "Manual drive started.");
}

static void HandleTurn(void)
{
    if (!ManualControlAllowed())
    {
        server.send(
            409,
            "text/plain",
            "Manual turn rejected. Motion is not ready or ROS2/Nav2 cmd_vel direct drive is active. Stop Nav2 or press STOP first."
        );
        return;
    }

    if (manual_turn_active)
    {
        server.send(409, "text/plain", "Manual turn already active.");
        return;
    }

    if (manual_turn_queue == NULL)
    {
        server.send(500, "text/plain", "Manual turn queue is not ready.");
        return;
    }

    if (!server.hasArg("direction"))
    {
        server.send(400, "text/plain", "Missing turn direction.");
        return;
    }

    float angle_deg = MANUAL_DEFAULT_TURN_DEG;

    if (!ReadFloatArgument(
            "angle",
            MANUAL_MIN_TURN_DEG,
            MANUAL_MAX_TURN_DEG,
            &angle_deg))
    {
        server.send(400, "text/plain", "Turn angle must be 1 to 90 degrees.");
        return;
    }

    String direction = server.arg("direction");

    ManualTurnCommand command;

    if (direction == "left")
    {
        command.angle_deg = -angle_deg;
    }
    else if (direction == "right")
    {
        command.angle_deg = angle_deg;
    }
    else
    {
        server.send(400, "text/plain", "Direction must be left or right.");
        return;
    }

    CmdVelPidReceiver_EmergencyStop();
    MotionControl_RequestStop();
    MotionControl_Stop();

    manual_straight_active = false;

    if (xQueueSend(manual_turn_queue, &command, 0) != pdTRUE)
    {
        server.send(409, "text/plain", "Turn queue busy.");
        return;
    }

    server.send(202, "text/plain", "Manual turn accepted.");
}

static void HandleStop(void)
{
    manual_straight_active = false;

    if (manual_turn_queue != NULL)
    {
        xQueueReset(manual_turn_queue);
    }

    CmdVelPidReceiver_EmergencyStop();

    MotionControl_RequestStop();
    MotionControl_Stop();

    server.send(200, "text/plain", "STOP sent.");
}

static void HandleStatus(void)
{
    float target_angle = 0.0f;
    float current_angle = 0.0f;
    float angle_error = 0.0f;

    float target_distance = 0.0f;
    float current_distance = 0.0f;
    float remaining_distance = 0.0f;

    float power_up_angle = 0.0f;
    float movement_start_angle = 0.0f;
    float relative_heading = 0.0f;
    float heading_error = 0.0f;
    float gyro_z = 0.0f;
    float correction = 0.0f;
    float motor_a = 0.0f;
    float motor_b = 0.0f;

    MotionControl_GetDebug(
        &target_angle,
        &current_angle,
        &angle_error
    );

    MotionControl_GetDistanceDebug(
        &target_distance,
        &current_distance,
        &remaining_distance
    );

    MotionControl_GetHeadingStatus(
        &power_up_angle,
        &movement_start_angle,
        &relative_heading,
        &heading_error,
        &gyro_z,
        &correction,
        &motor_a,
        &motor_b
    );

    String json;
    json.reserve(1600);

    json += "{";

    json += "\"motion_ready\":";
    json += motion_control_ready ? "true" : "false";
    json += ",";

    json += "\"manual_straight_active\":";
    json += manual_straight_active ? "true" : "false";
    json += ",";

    json += "\"manual_turn_active\":";
    json += manual_turn_active ? "true" : "false";
    json += ",";

    json += "\"imu_ready\":";
    json += MotionControl_IsIMUReady() ? "true" : "false";
    json += ",";

    json += "\"odometry_stream\":";
    json += OdometryStream_IsRunning() ? "true" : "false";
    json += ",";

    json += "\"cmd_vel_pid_receiver\":";
    json += CmdVelPidReceiver_IsRunning() ? "true" : "false";
    json += ",";

    json += "\"cmd_vel_direct_drive\":";
    json += CmdVelPidReceiver_IsDirectDriveActive() ? "true" : "false";
    json += ",";

    json += "\"power_up_angle_deg\":";
    json += String(power_up_angle, 2);
    json += ",";

    json += "\"movement_start_angle_deg\":";
    json += String(movement_start_angle, 2);
    json += ",";

    json += "\"relative_heading_deg\":";
    json += String(relative_heading, 2);
    json += ",";

    json += "\"heading_error_deg\":";
    json += String(heading_error, 2);
    json += ",";

    json += "\"gyro_z_dps\":";
    json += String(gyro_z, 2);
    json += ",";

    json += "\"correction_percent\":";
    json += String(correction, 2);
    json += ",";

    json += "\"target_angle_deg\":";
    json += String(target_angle, 2);
    json += ",";

    json += "\"current_angle_deg\":";
    json += String(current_angle, 2);
    json += ",";

    json += "\"angle_error_deg\":";
    json += String(angle_error, 2);
    json += ",";

    json += "\"target_distance_m\":";
    json += String(target_distance, 3);
    json += ",";

    json += "\"current_distance_m\":";
    json += String(current_distance, 3);
    json += ",";

    json += "\"remaining_distance_m\":";
    json += String(remaining_distance, 3);
    json += ",";

    json += "\"motor_a_percent\":";
    json += String(motor_a, 1);
    json += ",";

    json += "\"motor_b_percent\":";
    json += String(motor_b, 1);
    json += ",";

    json += "\"station_ip\":\"";
    json += WiFi.status() == WL_CONNECTED
        ? WiFi.localIP().toString()
        : "not connected";
    json += "\",";

    json += "\"ap_ip\":\"";
    json += WiFi.softAPIP().toString();
    json += "\",";

    json += "\"ap_clients\":";
    json += String(WiFi.softAPgetStationNum());
    json += ",";

    json += "\"pi_ip\":\"";
    json += RASPBERRY_PI_IP.toString();
    json += "\"";

    json += "}";

    server.send(200, "application/json", json);
}

static void HandleCmdVelStatus(void)
{
    server.send(
        200,
        "text/plain",
        CmdVelPidReceiver_GetStatusText()
    );
}

static void HandleNotFound(void)
{
    server.send(404, "text/plain", "Not found.");
}

// ============================================================
// Tasks
// ============================================================

static void WebServerTask(void *parameter)
{
    (void)parameter;

    for (;;)
    {
        server.handleClient();

        vTaskDelay(
            pdMS_TO_TICKS(2)
        );
    }
}

static void ManualTurnTask(void *parameter)
{
    (void)parameter;

    ManualTurnCommand command;

    for (;;)
    {
        if (xQueueReceive(
                manual_turn_queue,
                &command,
                portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        manual_turn_active = true;
        manual_straight_active = false;

        Serial.println();
        Serial.print("Manual web turn: ");
        Serial.print(command.angle_deg, 2);
        Serial.println(" deg");

        int result = MotionControl_TurnAngle(
            command.angle_deg
        );

        MotionControl_Stop();

        Serial.print("Manual web turn result: ");
        Serial.println(result ? "SUCCESS" : "FAILED OR STOPPED");

        manual_turn_active = false;
    }
}

// ============================================================
// Wi-Fi / web / ROS services
// ============================================================

static void StartWiFiAndWebServer(void)
{
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);

    bool ap_started = WiFi.softAP(
        ROBOT_AP_NAME,
        ROBOT_AP_PASSWORD,
        ROBOT_AP_CHANNEL,
        ROBOT_AP_HIDDEN,
        ROBOT_AP_MAX_CLIENTS
    );

    if (ap_started)
    {
        Serial.print("Robot AP started: ");
        Serial.println(ROBOT_AP_NAME);

        Serial.print("Robot AP IP: ");
        Serial.println(WiFi.softAPIP());

        Serial.print("Robot AP max clients: ");
        Serial.println(ROBOT_AP_MAX_CLIENTS);
    }
    else
    {
        Serial.println("Unable to start robot AP.");
    }

    Serial.print("Starting station Wi-Fi connection to: ");
    Serial.println(WIFI_STA_SSID);

    WiFi.begin(
        WIFI_STA_SSID,
        WIFI_STA_PASSWORD
    );

    server.on("/", HTTP_GET, HandleRoot);
    server.on("/drive", HTTP_POST, HandleDrive);
    server.on("/turn", HTTP_POST, HandleTurn);
    server.on("/stop", HTTP_POST, HandleStop);
    server.on("/status", HTTP_GET, HandleStatus);
    server.on("/cmdvel", HTTP_GET, HandleCmdVelStatus);
    server.onNotFound(HandleNotFound);

    server.begin();

    Serial.println("Manual web server started.");
}

static void StartOdometryStreamIfPossible(void)
{
    if (!motion_control_ready)
    {
        return;
    }

    if (OdometryStream_IsRunning())
    {
        return;
    }

    Serial.println("Starting odometry stream: USB Serial + optional UDP.");

    if (!OdometryStream_Init(
            RASPBERRY_PI_IP,
            ODOMETRY_UDP_PORT,
            ODOMETRY_INTERVAL_MS))
    {
        Serial.println("Odometry stream did not start.");
    }
}

static void StartCmdVelPidReceiverIfPossible(void)
{
    if (!motion_control_ready)
    {
        return;
    }

    if (CmdVelPidReceiver_IsRunning())
    {
        return;
    }

    Serial.println("Starting CMD_VEL receiver: USB Serial + optional UDP.");

    if (!CmdVelPidReceiver_Init(CMD_VEL_UDP_PORT))
    {
        Serial.println("CMD_VEL receiver did not start.");
    }
}

// ============================================================
// Arduino setup / loop
// ============================================================

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("====================================");
    Serial.println("SAR ROBOT MANUAL + ROS2 STARTING");
    Serial.println("====================================");

    StartWiFiAndWebServer();

    BaseType_t web_task_result =
        xTaskCreatePinnedToCore(
            WebServerTask,
            "web_server",
            6144,
            NULL,
            1,
            &web_server_task_handle,
            0
        );

    if (web_task_result != pdPASS)
    {
        Serial.println("Unable to create web server task.");

        while (true)
        {
            delay(1000);
        }
    }

    manual_turn_queue =
        xQueueCreate(
            1,
            sizeof(ManualTurnCommand)
        );

    if (manual_turn_queue == NULL)
    {
        Serial.println("Unable to create manual turn queue.");

        while (true)
        {
            delay(1000);
        }
    }

    if (!MotionControl_Init(
            IMU_SDA_PIN,
            IMU_SCL_PIN))
    {
        motion_control_ready = false;

        Serial.println("Motion control initialization failed.");
        Serial.println("Website is running, but robot movement is disabled.");

        return;
    }

    motion_control_ready = true;

    MotionControl_Stop();

    BaseType_t manual_turn_task_result =
        xTaskCreatePinnedToCore(
            ManualTurnTask,
            "manual_turn",
            8192,
            NULL,
            2,
            &manual_turn_task_handle,
            1
        );

    if (manual_turn_task_result != pdPASS)
    {
        motion_control_ready = false;

        Serial.println("Unable to create manual turn task.");
        Serial.println("Website is running, but robot movement is disabled.");

        return;
    }

    StartOdometryStreamIfPossible();
    StartCmdVelPidReceiverIfPossible();

    Serial.println();
    Serial.println("SAR robot ready.");

    Serial.print("Website AP control: http://");
    Serial.println(WiFi.softAPIP());

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.print("Network control: http://");
        Serial.println(WiFi.localIP());
    }
    else
    {
        Serial.println("Station Wi-Fi not connected yet.");
        Serial.println("ROS2 services will start after station Wi-Fi connects.");
    }

    Serial.print("Odometry destination: ");
    Serial.print(RASPBERRY_PI_IP);
    Serial.print(":");
    Serial.println(ODOMETRY_UDP_PORT);

    Serial.print("CMD_VEL PID UDP port: ");
    Serial.println(CMD_VEL_UDP_PORT);
}

void loop()
{
    static unsigned long last_wifi_retry_ms = 0;

    if (WiFi.status() != WL_CONNECTED)
    {
        if (millis() - last_wifi_retry_ms >= WIFI_RETRY_INTERVAL_MS)
        {
            last_wifi_retry_ms = millis();

            Serial.println("Retrying station Wi-Fi connection...");
            WiFi.reconnect();
        }
    }
    else
    {
        StartOdometryStreamIfPossible();
        StartCmdVelPidReceiverIfPossible();
    }

    delay(500);
}