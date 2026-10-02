#include "RideLabWiFi.h"

#include "arduino_secrets.h"

#include <limits.h>
#include <string.h>

#if !defined(SECRET_SSID_1)
#if defined(SECRET_SSID) && defined(SECRET_PASS)
#define SECRET_SSID_1 SECRET_SSID
#define SECRET_PASS_1 SECRET_PASS
#else
#define SECRET_SSID_1 ""
#define SECRET_PASS_1 ""
#endif
#endif

#ifndef SECRET_SSID_2
#define SECRET_SSID_2 ""
#define SECRET_PASS_2 ""
#endif
#ifndef SECRET_SSID_3
#define SECRET_SSID_3 ""
#define SECRET_PASS_3 ""
#endif
#ifndef SECRET_SSID_4
#define SECRET_SSID_4 ""
#define SECRET_PASS_4 ""
#endif

namespace {

struct WiFiProfile {
  const char* ssid;
  const char* password;
};

constexpr WiFiProfile kProfiles[] = {
  { SECRET_SSID_1, SECRET_PASS_1 },
  { SECRET_SSID_2, SECRET_PASS_2 },
  { SECRET_SSID_3, SECRET_PASS_3 },
  { SECRET_SSID_4, SECRET_PASS_4 },
};

constexpr size_t kProfileCount = sizeof(kProfiles) / sizeof(kProfiles[0]);

}  // namespace

bool RideLabWiFi::profileConfigured(size_t index) const {
  if (index >= kProfileCount) return false;
  const WiFiProfile& profile = kProfiles[index];
  return profile.ssid[0] != '\0' && profile.password[0] != '\0' &&
      strcmp(profile.password, "replace-with-hotspot-password") != 0;
}

size_t RideLabWiFi::configuredProfileCount() const {
  size_t count = 0;
  for (size_t index = 0; index < kProfileCount; ++index) {
    if (profileConfigured(index)) ++count;
  }
  return count;
}

int RideLabWiFi::findBestVisibleProfile(bool skipAttempted) {
  const int networkCount = WiFi.scanNetworks();
  int bestProfile = -1;
  long bestRssi = LONG_MIN;

  if (networkCount <= 0) return -1;
  for (size_t profileIndex = 0; profileIndex < kProfileCount; ++profileIndex) {
    if (!profileConfigured(profileIndex)) continue;
    if (skipAttempted && (attemptedMask_ & (1U << profileIndex)) != 0U) continue;

    for (int networkIndex = 0; networkIndex < networkCount; ++networkIndex) {
      const String scannedSsid = WiFi.SSID(networkIndex);
      if (!scannedSsid.equals(kProfiles[profileIndex].ssid)) continue;
      const long rssi = WiFi.RSSI(networkIndex);
      if (bestProfile < 0 || rssi > bestRssi) {
        bestProfile = static_cast<int>(profileIndex);
        bestRssi = rssi;
      }
    }
  }
  return bestProfile;
}

void RideLabWiFi::poll(uint32_t retryMs) {
  if (connected()) {
    attemptedMask_ = 0;
    return;
  }
  if (configuredProfileCount() == 0) return;

  const uint32_t now = millis();
  if (lastAttemptMs_ != UINT32_MAX &&
      static_cast<uint32_t>(now - lastAttemptMs_) < retryMs) return;
  lastAttemptMs_ = now;

  int profileIndex = findBestVisibleProfile(true);
  if (profileIndex < 0) {
    attemptedMask_ = 0;
    profileIndex = findBestVisibleProfile(false);
  }
  if (profileIndex < 0) {
    Serial.println(F("[WIFI] no configured network is currently visible"));
    return;
  }

  attemptedMask_ |= static_cast<uint8_t>(1U << profileIndex);
  const WiFiProfile& profile = kProfiles[profileIndex];
  Serial.print(F("[WIFI] connecting to "));
  Serial.println(profile.ssid);
  WiFi.disconnect();
  delay(50);
  const int status = WiFi.begin(profile.ssid, profile.password);
  if (status == WL_CONNECTED) {
    attemptedMask_ = 0;
    Serial.print(F("[WIFI] connected to "));
    Serial.println(profile.ssid);
  } else {
    Serial.print(F("[WIFI] connect status="));
    Serial.println(status);
  }
}
