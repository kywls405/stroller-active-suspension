#pragma once

#include <Arduino.h>
#include <Wire.h>

class Mpu6050Sensor {
 public:
  struct Sample {
    float accelMps2[3] = {0.0f, 0.0f, 0.0f};
    float gyroRads[3] = {0.0f, 0.0f, 0.0f};
    uint32_t timestampUs = 0;
    bool valid = false;
  };

  bool begin();
  bool read(Sample& sample);
  bool initialized() const { return initialized_; }
  uint8_t address() const { return address_; }
  uint8_t whoAmI() const { return whoAmI_; }
  bool standardIdentity() const { return whoAmI_ == 0x68 || whoAmI_ == 0x69; }
  size_t calibrationSamples() const { return calibrationSamples_; }
  const char* lastError() const { return lastError_; }

 private:
  bool probe(uint8_t address);
  bool writeRegister(uint8_t reg, uint8_t value);
  bool readRegisters(uint8_t reg, uint8_t* data, size_t length);
  bool readRaw(int16_t accel[3], int16_t gyro[3]);
  bool calibrateGyro();

  uint8_t address_ = 0x68;
  uint8_t whoAmI_ = 0;
  bool initialized_ = false;
  uint8_t consecutiveReadFailures_ = 0;
  size_t calibrationSamples_ = 0;
  const char* lastError_ = "not initialized";
  float gyroBias_[3] = {0.0f, 0.0f, 0.0f};
};
