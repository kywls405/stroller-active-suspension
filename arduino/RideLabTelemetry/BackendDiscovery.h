#pragma once

#include <Arduino.h>
#include <WiFiS3.h>
#include <WiFiUdp.h>

class BackendDiscovery {
 public:
  bool begin(uint16_t localPort);
  void stop();
  void poll(const char* deviceId, uint16_t discoveryPort, uint32_t retryMs);
  void invalidate();

  bool started() const { return started_; }
  bool hasBackend() const { return hasBackend_; }
  const char* host() const { return backendHost_; }
  uint16_t port() const { return backendPort_; }

 private:
  void sendRequest(const char* deviceId, uint16_t discoveryPort);
  void receiveResponses(const char* deviceId);
  static IPAddress broadcastAddress();

  WiFiUDP udp_;
  bool started_ = false;
  bool hasBackend_ = false;
  uint32_t nonce_ = 0;
  uint32_t lastRequestMs_ = UINT32_MAX;
  uint16_t backendPort_ = 0;
  char backendHost_[16] = {};
};
