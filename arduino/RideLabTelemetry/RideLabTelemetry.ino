#include <Arduino.h>
#include <WiFiS3.h>

#include "AppConfig.h"
#include "BackendDiscovery.h"
#include "LocalWebSocket.h"
#include "Mpu6050Sensor.h"
#include "RideLabWiFi.h"
#include "Stm32Telemetry.h"
#include "TelemetryJson.h"

namespace {

Mpu6050Sensor seatImu;
Mpu6050Sensor::Sample seatSample;
Stm32TelemetryReceiver stm32;
Stm32CommandSender stm32Commands;
LocalWebSocket webSocket;
RideLabWiFi wifiManager;
BackendDiscovery backendDiscovery;

char telemetryJson[1800];
char webSocketPath[128];

uint32_t telemetrySequence = 0;
uint32_t lastSeatSampleMs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastWebSocketAttemptMs = UINT32_MAX - AppConfig::kWebSocketRetryMs;
uint32_t lastDiscoverySocketAttemptMs = UINT32_MAX - AppConfig::kDiscoveryRetryMs;
uint32_t lastStatusMs = 0;
uint32_t lastStm32ControlMs = 0;
uint32_t lastImuInitAttemptMs = 0;
uint32_t lastWebCommandId = 0;
uint32_t lastWebCommandMs = 0;
bool activeRequested = false;
bool haveWebCommand = false;
bool activeLinkFaultLatched = false;
bool webOverrideValid = false; // Boot AUTO; an explicit OFF remains latched.
uint8_t webSocketFailureCount = 0;

void printMpuReady() {
  Serial.print(F("[MPU6050] ready, address=0x"));
  Serial.print(seatImu.address(), HEX);
  Serial.print(F(", WHO_AM_I=0x"));
  Serial.print(seatImu.whoAmI(), HEX);
  Serial.print(F(", calibration_samples="));
  Serial.println(seatImu.calibrationSamples());
  if (!seatImu.standardIdentity()) {
    Serial.println(F("[MPU6050] warning: non-standard WHO_AM_I; compatible sensor accepted"));
  }
}

void printMpuInitFailure() {
  Serial.print(F("[MPU6050] initialization failed: "));
  Serial.println(seatImu.lastError());
}

void printIpAddress(const IPAddress& ip) {
  Serial.print(ip[0]); Serial.print('.');
  Serial.print(ip[1]); Serial.print('.');
  Serial.print(ip[2]); Serial.print('.');
  Serial.println(ip[3]);
}

void maintainNetwork() {
  wifiManager.poll(AppConfig::kWiFiRetryMs);
  if (!wifiManager.connected()) {
    webSocket.stop();
    if (backendDiscovery.started()) backendDiscovery.stop();
    webSocketFailureCount = 0;
    return;
  }

  if (!backendDiscovery.started()) {
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - lastDiscoverySocketAttemptMs) <
        AppConfig::kDiscoveryRetryMs) {
      return;
    }
    lastDiscoverySocketAttemptMs = now;
    Serial.print(F("[WIFI] local IP="));
    printIpAddress(WiFi.localIP());
    if (!backendDiscovery.begin(AppConfig::kDiscoveryLocalPort)) return;
  }
  backendDiscovery.poll(
      AppConfig::kDeviceId,
      AppConfig::kDiscoveryPort,
      AppConfig::kDiscoveryRetryMs);
}

void maintainWebSocket() {
  webSocket.poll();
  if (WiFi.status() != WL_CONNECTED || webSocket.connected()) return;
  if (!backendDiscovery.hasBackend()) return;

  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastWebSocketAttemptMs) < AppConfig::kWebSocketRetryMs) return;
  lastWebSocketAttemptMs = now;

  Serial.print(F("[WS] connecting to "));
  Serial.print(backendDiscovery.host());
  Serial.print(':');
  Serial.println(backendDiscovery.port());
  if (webSocket.begin(backendDiscovery.host(), backendDiscovery.port(), webSocketPath)) {
    webSocketFailureCount = 0;
    Serial.println(F("[WS] connected"));
  } else {
    Serial.print(F("[WS] connection failed, HTTP="));
    Serial.println(webSocket.lastHttpStatus());
    ++webSocketFailureCount;
    if (webSocketFailureCount >= AppConfig::kWebSocketFailuresBeforeRediscovery) {
      Serial.println(F("[DISCOVERY] cached backend unreachable; searching again"));
      webSocketFailureCount = 0;
      backendDiscovery.invalidate();
    }
  }
}

void processWebCommands() {
  if (!webSocket.connected()) {
    if (activeRequested) Serial.println(F("[ACTIVE] WebSocket lost; forcing OFF"));
    if (activeRequested) activeLinkFaultLatched = true;
    activeRequested = false;
    haveWebCommand = false;
    return;
  }

  char message[160];
  while (webSocket.readText(message, sizeof(message))) {
    if (strstr(message, "active_suspension_command") == nullptr) continue;

    const char* enabledField = strstr(message, "\"enabled\"");
    const char* commandField = strstr(message, "\"command_id\"");
    const char* overrideField = strstr(message, "\"override\"");
    if (enabledField == nullptr || commandField == nullptr) continue;
    const char* enabledValue = strchr(enabledField, ':');
    const char* commandValue = strchr(commandField, ':');
    if (enabledValue == nullptr || commandValue == nullptr) continue;
    do { ++enabledValue; } while (*enabledValue == ' ' || *enabledValue == '\t');
    do { ++commandValue; } while (*commandValue == ' ' || *commandValue == '\t');

    // An old backend has no override field: honor its OFF, never ignore it.
    bool explicitOverride = true;
    if (overrideField != nullptr) {
      const char* value = strchr(overrideField, ':');
      if (value == nullptr) continue;
      do { ++value; } while (*value == ' ' || *value == '\t');
      if (strncmp(value, "false", 5) == 0) explicitOverride = false;
      else if (strncmp(value, "true", 4) != 0) continue;
    }
    if (strncmp(enabledValue, "true", 4) != 0 && strncmp(enabledValue, "false", 5) != 0) continue;

    const bool requested = strncmp(enabledValue, "true", 4) == 0;
    const bool previousActive = activeRequested;
    const bool previousLatch = activeLinkFaultLatched;
    const bool previousHaveCommand = haveWebCommand;
    lastWebCommandId = strtoul(commandValue, nullptr, 10);
    lastWebCommandMs = millis();
    haveWebCommand = true;
    if (!explicitOverride) {
      // Backend restart/default state cannot sustain a previous remote ON.
      if (webOverrideValid && activeRequested) {
        activeRequested = false;
        activeLinkFaultLatched = true;
      }
      continue; // Default heartbeat must not clear an OFF latch.
    }
    webOverrideValid = true;
    if (!requested) {
      activeRequested = false;
      activeLinkFaultLatched = false;
    } else {
      activeRequested = !activeLinkFaultLatched;
    }
    if (!previousHaveCommand || (activeRequested != previousActive) ||
        (activeLinkFaultLatched != previousLatch)) {
      Serial.print(F("[ACTIVE] command_id="));
      Serial.print(lastWebCommandId);
      Serial.print(F(" requested="));
      Serial.print(requested ? F("ON") : F("OFF"));
      if (requested && activeLinkFaultLatched) {
        Serial.println(F(" blocked; send OFF before re-arming"));
      } else {
        Serial.println();
      }
    }
  }

  if (haveWebCommand &&
      static_cast<uint32_t>(millis() - lastWebCommandMs) >
          AppConfig::kWebCommandTimeoutMs) {
    activeRequested = false;
    haveWebCommand = false;
    if (webOverrideValid) activeLinkFaultLatched = true;
    Serial.println(F("[ACTIVE] server command heartbeat timeout; forcing OFF"));
  }
}

void sampleSeatImu() {
  const uint32_t now = millis();
  if (!seatImu.initialized()) {
    if (static_cast<uint32_t>(now - lastImuInitAttemptMs) >= 2000U) {
      lastImuInitAttemptMs = now;
      Serial.println(F("[MPU6050] retrying initialization; keep the seat still"));
      if (seatImu.begin()) {
        printMpuReady();
      } else {
        printMpuInitFailure();
      }
    }
    return;
  }
  if (static_cast<uint32_t>(now - lastSeatSampleMs) < AppConfig::kSeatSamplePeriodMs) return;
  lastSeatSampleMs = now;
  if (!seatImu.read(seatSample) && !seatImu.initialized()) {
    Serial.println(F("[MPU6050] repeated read failures; reinitializing"));
  }
}

void sendTelemetry() {
  if (!webSocket.connected()) return;
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastTelemetryMs) < AppConfig::kTelemetryPeriodMs) return;
  lastTelemetryMs = now;

  const bool seatFresh = seatSample.valid &&
      static_cast<uint32_t>(micros() - seatSample.timestampUs) <= 200000U;
  size_t length = buildTelemetryJson(
      telemetryJson,
      sizeof(telemetryJson),
      telemetrySequence,
      micros(),
      seatSample,
      seatFresh,
      stm32,
      WiFi.RSSI(),
      AppConfig::kDeviceId,
      AppConfig::kStm32TimeoutMs);

  if (length == 0) {
    Serial.println(F("[JSON] output buffer overflow"));
    return;
  }
  if (!webSocket.sendText(telemetryJson, length)) {
    Serial.println(F("[WS] send failed; reconnecting"));
    webSocket.stop();
    return;
  }
  ++telemetrySequence;
}

void sendStm32Control() {
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastStm32ControlMs) <
      AppConfig::kStm32ControlPeriodMs) return;
  lastStm32ControlMs = now;

  const bool seatFresh = seatSample.valid &&
      static_cast<uint32_t>(micros() - seatSample.timestampUs) <= 200000U;

  if (!stm32Commands.sendControl(Serial1,
                                 activeRequested && haveWebCommand,
                                 seatFresh,
                                 seatSample.accelMps2,
                                 seatSample.gyroRads,
                                 webOverrideValid)) {
    Serial.println(F("[STM32 CMD] control frame send failed"));
  }
}

void printStatus() {
  const uint32_t now = millis();
  if (static_cast<uint32_t>(now - lastStatusMs) < AppConfig::kStatusPeriodMs) return;
  lastStatusMs = now;

  Serial.print(F("[STATUS] imu="));
  Serial.print(seatSample.valid ? F("OK") : F("NO_DATA"));
  Serial.print(F(" wifi="));
  Serial.print(WiFi.status() == WL_CONNECTED ? F("OK") : F("OFF"));
  Serial.print(F(" ws="));
  Serial.print(webSocket.connected() ? F("OK") : F("OFF"));
  Serial.print(F(" backend="));
  Serial.print(backendDiscovery.hasBackend() ? backendDiscovery.host() : "SEARCH");
  Serial.print(F(" stm32="));
  Serial.print(stm32.fresh(AppConfig::kStm32TimeoutMs) ? F("OK") : F("NO_DATA"));
  Serial.print(F(" cmd_tx="));
  Serial.print(stm32Commands.sentCount());
  Serial.print(F(" active_req="));
  Serial.print(!webOverrideValid ? F("AUTO") : activeRequested && haveWebCommand ? F("ON") : F("OFF"));
  if (activeLinkFaultLatched) Serial.print(F("(LATCHED)"));
  Serial.print(F(" tx="));
  Serial.println(telemetrySequence);
}

}  // namespace

void setup() {
  Serial.begin(AppConfig::kDebugBaud);
  Serial1.begin(AppConfig::kStm32Baud);
  delay(300);

  snprintf(webSocketPath, sizeof(webSocketPath),
           "/ws/device/%s?token=%s",
           AppConfig::kDeviceId, AppConfig::kDeviceToken);

  Serial.println(F("\n[BOOT] RideLab UNO R4 WiFi telemetry"));
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println(F("[WIFI] module not detected"));
  }
  Serial.print(F("[WIFI] configured profiles="));
  Serial.println(wifiManager.configuredProfileCount());
  if (wifiManager.configuredProfileCount() == 0) {
    Serial.println(F("[CONFIG] enter at least one Wi-Fi profile in arduino_secrets.h"));
  }

  Serial.println(F("[MPU6050] initializing; keep the seat still for gyro calibration"));
  if (seatImu.begin()) {
    printMpuReady();
  } else {
    printMpuInitFailure();
    Serial.println(F("[MPU6050] will retry every 2 seconds"));
  }
}

void loop() {
  stm32.poll(Serial1);
  sampleSeatImu();
  maintainNetwork();
  maintainWebSocket();
  processWebCommands();
  sendStm32Control();
  sendTelemetry();
  printStatus();
}
