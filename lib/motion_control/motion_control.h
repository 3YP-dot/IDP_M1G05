#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MOTION_STRAIGHT_STOPPED = 0,
    MOTION_STRAIGHT_FORWARD,
    MOTION_STRAIGHT_BACKWARD
} MotionControl_StraightMode;

typedef enum
{
    MOTION_AUTONOMOUS_IDLE = 0,
    MOTION_AUTONOMOUS_TURNING,
    MOTION_AUTONOMOUS_MOVING,
    MOTION_AUTONOMOUS_COMPLETE,
    MOTION_AUTONOMOUS_STOPPED,
    MOTION_AUTONOMOUS_FAILED
} MotionControl_AutonomousState;

/*
    Initialize motor PWM, MPU9250 and the continuous IMU/PID task.

    Start Wi-Fi before calling this function because MPU9250 startup and
    gyro calibration are blocking.
*/
int MotionControl_Init(int imu_sda_pin,
                       int imu_scl_pin);

/*
    Optional callback used while a blocking turn or distance command is
    running. It can service a synchronous web server or another project
    task that must be polled.
*/
void MotionControl_SetServiceCallback(
    void (*callback)(void));

/*
    Main requested API.

    Positive angle    = turn right
    Negative angle    = turn left
    Positive distance = move forward
    Negative distance = move backward

    The two-argument version uses the default 90% drive power.
*/
int MotionControl_MoveTo(float target_angle_deg,
                         float target_distance_m);

int MotionControl_AutonomousMove(
    float target_angle_deg,
    float target_distance_m,
    float speed_percent);

/*
    Individual PID-controlled operations.
*/
int MotionControl_TurnAngle(
    float target_angle_deg);

int MotionControl_MoveDistance(
    float target_distance_m,
    float speed_percent);

int MotionControl_TurnRight90(void);
int MotionControl_TurnLeft90(void);

/*
    Perform one full right rotation using two PID-controlled 180-degree
    turns.
*/
int MotionControl_Turn360(void);

/*
    Continuous manual straight movement with IMU PID heading hold.
*/
int MotionControl_StartStraight(
    int direction,
    float speed_percent);

void MotionControl_MoveForwardCorrected(
    float speed_percent);

void MotionControl_MoveBackwardCorrected(
    float speed_percent);

void MotionControl_StopStraight(void);
void MotionControl_CaptureStraightHeading(void);
void MotionControl_ResetHeading(void);

/*
    Emergency stop.
*/
void MotionControl_RequestStop(void);
void MotionControl_Stop(void);

/*
    State and debugging.
*/
int MotionControl_IsIMUReady(void);

MotionControl_StraightMode
MotionControl_GetStraightMode(void);

MotionControl_AutonomousState
MotionControl_GetAutonomousState(void);

void MotionControl_GetDebug(
    float *target_angle,
    float *current_angle,
    float *error_angle);

void MotionControl_GetDistanceDebug(
    float *target_distance_m,
    float *current_distance_m,
    float *remaining_distance_m);

void MotionControl_GetHeadingStatus(
    float *power_up_angle_deg,
    float *movement_start_angle_deg,
    float *relative_heading_deg,
    float *heading_error_deg,
    float *gyro_z_dps,
    float *correction_percent,
    float *motor_a_percent,
    float *motor_b_percent);

#ifdef __cplusplus
}
#endif

#endif