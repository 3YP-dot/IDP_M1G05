#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "odometry_stream.h"
#include "motion_control.h"
#include "encoder.h"

// Local ESP32 UDP port. It only needs to be different from the Pi port.
#define ODOMETRY_LOCAL_UDP_PORT 5006

static WiFiUDP odometry_udp;

static IPAddress odometry_pi_ip;
static uint16_t odometry_pi_port = 5005;
static uint32_t odometry_interval_ms = 50;

static volatile int odometry_stream_running = 0;

static TaskHandle_t odometry_task_handle = NULL;

static void OdometryStream_Task(void *parameter)
{
    (void)parameter;

    uint32_t sequence_number = 0;

    for (;;)
    {
        if (!odometry_stream_running)
        {
            break;
        }

        int32_t motor_a_count =
            Encoder_GetCount(
                ENCODER_MOTOR_A
            );

        int32_t motor_b_count =
            Encoder_GetCount(
                ENCODER_MOTOR_B
            );

        float power_up_angle_deg = 0.0f;

        MotionControl_GetHeadingStatus(
            &power_up_angle_deg,
            NULL,
            NULL,
            NULL,
            NULL,
            NULL,
            NULL,
            NULL
        );

        int imu_ready =
            MotionControl_IsIMUReady();

        /*
            Packet format:

            ODOM,
            sequence,
            ESP32 milliseconds,
            Motor A cumulative count,
            Motor B cumulative count,
            heading in degrees,
            IMU ready
        */
        char packet[180];

        int packet_length =
            snprintf(
                packet,
                sizeof(packet),
                "ODOM,%lu,%lu,%ld,%ld,%.6f,%d\n",
                (unsigned long)sequence_number,
                (unsigned long)millis(),
                (long)motor_a_count,
                (long)motor_b_count,
                power_up_angle_deg,
                imu_ready
            );

        if (packet_length > 0 &&
            packet_length <
                (int)sizeof(packet))
        {
            Serial.write((const uint8_t *)packet, packet_length);
            Serial.flush();

            if (WiFi.status() == WL_CONNECTED)
            {
                if (odometry_udp.beginPacket(
                        odometry_pi_ip,
                        odometry_pi_port))
                {
                    odometry_udp.write(
                        (const uint8_t *)packet,
                        packet_length
                    );

                    odometry_udp.endPacket();
                }
            }
        }

        sequence_number++;

        vTaskDelay(
            pdMS_TO_TICKS(
                odometry_interval_ms
            )
        );
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        odometry_udp.stop();
    }

    odometry_task_handle = NULL;

    vTaskDelete(NULL);
}

int OdometryStream_Init(
    const IPAddress &pi_ip,
    uint16_t pi_port,
    uint32_t interval_ms)
{
    if (odometry_stream_running)
    {
        return 1;
    }

    if (pi_port == 0)
    {
        Serial.println(
            "Odometry stream failed: invalid Pi port."
        );

        return 0;
    }

    if (interval_ms < 20)
    {
        interval_ms = 20;
    }

    odometry_pi_ip =
        pi_ip;

    odometry_pi_port =
        pi_port;

    odometry_interval_ms =
        interval_ms;

    if (WiFi.status() == WL_CONNECTED)
    {
        if (!odometry_udp.begin(
                ODOMETRY_LOCAL_UDP_PORT))
        {
        }
    }

    odometry_stream_running = 1;

    BaseType_t task_result =
        xTaskCreatePinnedToCore(
            OdometryStream_Task,
            "odometry_udp",
            4096,
            NULL,
            1,
            &odometry_task_handle,
            0
        );

    if (task_result != pdPASS)
    {
        odometry_stream_running = 0;
        odometry_udp.stop();

        Serial.println(
            "Odometry stream failed: task creation."
        );

        return 0;
    }

    Serial.print(
        "Odometry UDP destination: "
    );

    Serial.print(
        odometry_pi_ip
    );

    Serial.print(":");

    Serial.println(
        odometry_pi_port
    );

    Serial.print(
        "Odometry update interval: "
    );

    Serial.print(
        odometry_interval_ms
    );

    Serial.println(" ms");

    return 1;
}

void OdometryStream_Stop(void)
{
    odometry_stream_running = 0;
}

int OdometryStream_IsRunning(void)
{
    return odometry_stream_running;
}