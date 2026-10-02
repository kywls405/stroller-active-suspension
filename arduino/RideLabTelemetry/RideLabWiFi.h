#pragma once

#include <Arduino.h>
#include <WiFiS3.h>

class RideLabWiFi {
 public:
  void poll(uint32_t retryMs);
  bool connected() const { return WiFi.status() == WL_CONNECTED; }
  size_t configuredProfileCount() const;

 private:
  int findBestVisibleProfile(bool skipAttempted);
  bool profileConfigured(size_t index) const;

  uint32_t lastAttemptMs_ = UINT32_MAX;
  uint8_t attemptedMask_ = 0;
};
