#pragma once

#include <Arduino.h>

#include "Mpu6050Sensor.h"
#include "Stm32Telemetry.h"

size_t buildTelemetryJson(char* output,
                          size_t capacity,
                          uint32_t sequence,
                          uint32_t arduinoTimeUs,
                          const Mpu6050Sensor::Sample& seat,
                          bool seatValid,
                          const Stm32TelemetryReceiver& stm32,
                          int32_t wifiRssiDbm,
                          const char* deviceId,
                          uint32_t stm32TimeoutMs);

