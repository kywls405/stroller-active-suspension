#pragma once

#include <Arduino.h>

class Stm32TelemetryReceiver {
 public:
  struct Data {
    uint32_t sequence = 0;
    uint32_t timestampUs = 0;
    uint8_t appState = 0;
    uint8_t controlMode = 0;
    uint16_t faultCode = 0;
    float chassisAccel[3] = {};
    float chassisGyro[3] = {};
    float motorDuty[4] = {};
    int32_t encoderCount[4] = {};
    float encoderSpeedCps[4] = {};
    int32_t motorTarget[4] = {};
    int32_t positionError[4] = {};
    bool motorEnabled[4] = {};
    bool limitActive[4] = {};
    uint16_t controlLoopUs = 0;
    uint16_t telemetryDropCount = 0;
  };

  void poll(Stream& serial);
  bool fresh(uint32_t timeoutMs) const;
  bool hasFrame() const { return hasFrame_; }
  uint32_t packetAgeMs() const;
  uint32_t packetLoss() const { return packetLoss_; }
  uint32_t crcErrorCount() const { return crcErrorCount_; }
  const Data& data() const { return data_; }

 private:
  void feed(uint8_t byte);
  bool validateAndDecode();
  static uint16_t crc16Update(uint16_t crc, uint8_t data);
  static uint16_t readU16(const uint8_t* data);
  static uint32_t readU32(const uint8_t* data);
  static int32_t readI32(const uint8_t* data);
  static float readFloat(const uint8_t* data);

  uint8_t frame_[148] = {};
  size_t frameIndex_ = 0;
  Data data_;
  bool hasFrame_ = false;
  uint32_t lastFrameMs_ = 0;
  uint32_t packetLoss_ = 0;
  uint32_t crcErrorCount_ = 0;
};

class Stm32CommandSender {
 public:
  bool sendControl(Stream& serial,
                   bool activeEnabled,
                   bool seatImuValid,
                   const float seatAccelMps2[3],
                   const float seatGyroRads[3],
                   bool explicitOverride = true);
  uint32_t sentCount() const { return sequence_; }

 private:
  static uint16_t crc16Update(uint16_t crc, uint8_t data);
  static void writeU16(uint8_t* data, uint16_t value);
  static void writeU32(uint8_t* data, uint32_t value);
  static void writeFloat(uint8_t* data, float value);

  uint32_t sequence_ = 0;
};
