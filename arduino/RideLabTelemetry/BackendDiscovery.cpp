#include "BackendDiscovery.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr char kRequestMagic[] = "RIDELAB_DISCOVER_V1";
constexpr char kResponseMagic[] = "RIDELAB_BACKEND_V1";
constexpr size_t kPacketCapacity = 192;
}

bool BackendDiscovery::begin(uint16_t localPort) {
  stop();
  started_ = udp_.begin(localPort) == 1;
  lastRequestMs_ = UINT32_MAX;
  if (!started_) {
    Serial.println(F("[DISCOVERY] failed to open UDP socket"));
  }
  return started_;
}

void BackendDiscovery::stop() {
  if (started_) udp_.stop();
  started_ = false;
  invalidate();
}

void BackendDiscovery::invalidate() {
  hasBackend_ = false;
  backendHost_[0] = '\0';
  backendPort_ = 0;
  lastRequestMs_ = UINT32_MAX;
}

IPAddress BackendDiscovery::broadcastAddress() {
  const IPAddress local = WiFi.localIP();
  const IPAddress mask = WiFi.subnetMask();
  IPAddress broadcast;
  for (uint8_t index = 0; index < 4; ++index) {
    broadcast[index] = local[index] | static_cast<uint8_t>(~mask[index]);
  }
  return broadcast;
}

void BackendDiscovery::sendRequest(const char* deviceId, uint16_t discoveryPort) {
  char request[kPacketCapacity];
  nonce_ = millis();
  const int length = snprintf(request, sizeof(request), "%s|%s|%lu",
                              kRequestMagic, deviceId,
                              static_cast<unsigned long>(nonce_));
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(request)) return;

  const IPAddress broadcast = broadcastAddress();
  if (!udp_.beginPacket(broadcast, discoveryPort)) {
    Serial.println(F("[DISCOVERY] UDP beginPacket failed"));
    return;
  }
  udp_.write(reinterpret_cast<const uint8_t*>(request), static_cast<size_t>(length));
  if (!udp_.endPacket()) {
    Serial.println(F("[DISCOVERY] UDP send failed"));
    return;
  }
  Serial.println(F("[DISCOVERY] searching for RideLab backend"));
}

void BackendDiscovery::receiveResponses(const char* deviceId) {
  int packetSize;
  while ((packetSize = udp_.parsePacket()) > 0) {
    char packet[kPacketCapacity];
    const int readLength = udp_.read(
        packet, static_cast<int>(sizeof(packet) - 1U));
    if (readLength <= 0) continue;
    packet[readLength] = '\0';

    char* save = nullptr;
    const char* magic = strtok_r(packet, "|", &save);
    const char* responseDeviceId = strtok_r(nullptr, "|", &save);
    const char* nonceText = strtok_r(nullptr, "|", &save);
    const char* portText = strtok_r(nullptr, "|", &save);
    const char* extra = strtok_r(nullptr, "|", &save);
    if (magic == nullptr || responseDeviceId == nullptr ||
        nonceText == nullptr || portText == nullptr || extra != nullptr) {
      continue;
    }
    if (strcmp(magic, kResponseMagic) != 0 ||
        strcmp(responseDeviceId, deviceId) != 0) {
      continue;
    }

    char* end = nullptr;
    const unsigned long responseNonce = strtoul(nonceText, &end, 10);
    if (end == nonceText || *end != '\0' || responseNonce != nonce_) continue;
    const unsigned long responsePort = strtoul(portText, &end, 10);
    if (end == portText || *end != '\0' ||
        responsePort == 0UL || responsePort > 65535UL) {
      continue;
    }

    const IPAddress remote = udp_.remoteIP();
    snprintf(backendHost_, sizeof(backendHost_), "%u.%u.%u.%u",
             remote[0], remote[1], remote[2], remote[3]);
    backendPort_ = static_cast<uint16_t>(responsePort);
    hasBackend_ = true;
    Serial.print(F("[DISCOVERY] backend found at "));
    Serial.print(backendHost_);
    Serial.print(':');
    Serial.println(backendPort_);
  }
}

void BackendDiscovery::poll(const char* deviceId,
                            uint16_t discoveryPort,
                            uint32_t retryMs) {
  if (!started_) return;
  receiveResponses(deviceId);
  if (hasBackend_) return;

  const uint32_t now = millis();
  if (lastRequestMs_ != UINT32_MAX &&
      static_cast<uint32_t>(now - lastRequestMs_) < retryMs) return;
  lastRequestMs_ = now;
  sendRequest(deviceId, discoveryPort);
}
