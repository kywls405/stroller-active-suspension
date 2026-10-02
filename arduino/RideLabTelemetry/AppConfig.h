#pragma once

#include <Arduino.h>

namespace AppConfig {

constexpr char kDeviceId[] = "stroller-01";
constexpr char kDeviceToken[] = "replace-with-device-token";
constexpr uint16_t kDiscoveryPort = 8001;
constexpr uint16_t kDiscoveryLocalPort = 42101;

constexpr uint32_t kTelemetryPeriodMs = 20;
constexpr uint32_t kSeatSamplePeriodMs = 10;
constexpr uint32_t kStm32TimeoutMs = 500;
constexpr uint32_t kWiFiRetryMs = 5000;
constexpr uint32_t kDiscoveryRetryMs = 2000;
constexpr uint32_t kWebSocketRetryMs = 2000;
constexpr uint8_t kWebSocketFailuresBeforeRediscovery = 3;
constexpr uint32_t kWebCommandTimeoutMs = 1000;
constexpr uint32_t kStatusPeriodMs = 1000;
constexpr uint32_t kStm32ControlPeriodMs = 20;

constexpr uint32_t kDebugBaud = 115200;
constexpr uint32_t kStm32Baud = 115200;

}  // namespace AppConfig
