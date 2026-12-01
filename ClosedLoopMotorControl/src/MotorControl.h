#pragma once

#include "MotorController.h"

// ESP32-S3 reference adapter. Call from one task and service updates frequently.
bool beginMotorControl();
void setMotorTarget(MotorWheel wheel, uint8_t power, MotorDirection direction);
void updateMotorControl();
MotorStatus getMotorStatus(MotorWheel wheel);
