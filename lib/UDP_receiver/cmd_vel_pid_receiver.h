#pragma once

#include <Arduino.h>

int CmdVelPidReceiver_Init(uint16_t udp_port);

void CmdVelPidReceiver_EmergencyStop(void);

int CmdVelPidReceiver_IsRunning(void);

int CmdVelPidReceiver_IsDirectDriveActive(void);

String CmdVelPidReceiver_GetStatusText(void);