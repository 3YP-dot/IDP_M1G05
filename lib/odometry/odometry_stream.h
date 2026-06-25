#pragma once

#include <Arduino.h>
#include <IPAddress.h>

int OdometryStream_Init(
    const IPAddress &pi_ip,
    uint16_t pi_port = 5005,
    uint32_t interval_ms = 50
);

void OdometryStream_Stop(void);

int OdometryStream_IsRunning(void);