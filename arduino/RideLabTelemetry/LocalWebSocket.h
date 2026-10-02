#pragma once

#include <Arduino.h>
#include <WiFiS3.h>

class LocalWebSocket {
 public:
  bool begin(const char* host, uint16_t port, const char* path);
  bool sendText(const char* text, size_t length);
  bool readText(char* output, size_t capacity);
  void poll();
  void stop();
  bool connected();
  int lastHttpStatus() const { return lastHttpStatus_; }

 private:
  enum class RxState : uint8_t { kHeader1, kHeader2, kExtendedLength, kMask, kPayload };

  bool sendFrame(uint8_t opcode, const uint8_t* payload, size_t length);
  bool readHttpLine(char* buffer, size_t capacity, uint32_t deadlineMs);
  void beginPayload();
  void finishFrame();
  void resetRx();

  WiFiClient client_;
  int lastHttpStatus_ = 0;

  RxState rxState_ = RxState::kHeader1;
  uint8_t rxOpcode_ = 0;
  bool rxMasked_ = false;
  uint64_t rxLength_ = 0;
  uint64_t rxRead_ = 0;
  uint8_t rxExtended_[8] = {};
  uint8_t rxExtendedExpected_ = 0;
  uint8_t rxExtendedRead_ = 0;
  uint8_t rxMask_[4] = {};
  uint8_t rxMaskRead_ = 0;
  uint8_t rxControlPayload_[125] = {};
  size_t rxTextLength_ = 0;
  bool rxTextReady_ = false;
};
