#include "Mpu6050Sensor.h"

#include <math.h>

namespace {

constexpr uint8_t kRegSampleRateDivider = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPowerManagement1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr float kGravityMps2 = 9.80665f;
constexpr float kAccelLsbPerG = 8192.0f;       // +/- 4 g
constexpr float kGyroLsbPerDps = 65.5f;        // +/- 500 degree/s
constexpr float kDegToRad = 0.017453292519943295f;

int16_t readBigEndianI16(const uint8_t* data) {
  return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

}  // namespace

bool Mpu6050Sensor::begin() {
  initialized_ = false;
  consecutiveReadFailures_ = 0;
  calibrationSamples_ = 0;
  whoAmI_ = 0;
  lastError_ = "starting initialization";
  Wire.begin();
  // Use the same bus speed as the standalone sketch that was verified on this
  // board. If the wiring cannot sustain fast mode, retry the address probe at
  // standard-mode speed before reporting a failure.
  Wire.setClock(400000);

  if (!probe(0x68) && !probe(0x69)) {
    Wire.setClock(100000);
    delay(2);
    if (!probe(0x68) && !probe(0x69)) {
      lastError_ = "no I2C ACK at address 0x68 or 0x69";
      return false;
    }
  }

  // Match the initialization sequence used by MPU6050SerialTest. Some
  // compatible GY-521 modules stop acknowledging briefly after a software
  // reset, so wake the device directly instead of resetting it first.
  if (!writeRegister(kRegPowerManagement1, 0x01)) {
    lastError_ = "failed to wake device (PWR_MGMT_1)";
    return false;
  }
  delay(100);

  if (!writeRegister(kRegSampleRateDivider, 0x09)) {
    lastError_ = "failed to set sample-rate divider";
    return false;
  }
  if (!writeRegister(kRegConfig, 0x03)) {
    lastError_ = "failed to set digital low-pass filter";
    return false;
  }
  if (!writeRegister(kRegGyroConfig, 0x08)) {
    lastError_ = "failed to set gyro range";
    return false;
  }
  if (!writeRegister(kRegAccelConfig, 0x08)) {
    lastError_ = "failed to set accelerometer range";
    return false;
  }
  delay(50);

  if (!readRegisters(kRegWhoAmI, &whoAmI_, 1)) {
    lastError_ = "failed to read WHO_AM_I register";
    return false;
  }

  // Do not reject a responsive GY-521 solely because a compatible sensor
  // reports a different identity value. The value is printed by the caller so
  // an unexpected clone can still be identified.
  if (!calibrateGyro()) {
    lastError_ = "no samples received during gyro calibration";
    return false;
  }

  initialized_ = true;
  lastError_ = "none";
  return true;
}

bool Mpu6050Sensor::read(Sample& sample) {
  int16_t accel[3];
  int16_t gyro[3];
  if (!initialized_) {
    sample.valid = false;
    return false;
  }

  if (!readRaw(accel, gyro)) {
    sample.valid = false;
    lastError_ = "runtime sample read failed";
    if (consecutiveReadFailures_ < UINT8_MAX) {
      ++consecutiveReadFailures_;
    }
    // A transient I2C error is allowed to recover on the next sample. If the
    // bus keeps failing, make the main loop run the full initialization path.
    if (consecutiveReadFailures_ >= 3) {
      initialized_ = false;
    }
    return false;
  }

  consecutiveReadFailures_ = 0;
  lastError_ = "none";

  for (size_t axis = 0; axis < 3; ++axis) {
    sample.accelMps2[axis] = static_cast<float>(accel[axis]) *
                             (kGravityMps2 / kAccelLsbPerG);
    sample.gyroRads[axis] =
        (static_cast<float>(gyro[axis]) - gyroBias_[axis]) *
        (kDegToRad / kGyroLsbPerDps);
  }
  sample.timestampUs = micros();
  sample.valid = true;
  return true;
}

bool Mpu6050Sensor::probe(uint8_t address) {
  Wire.beginTransmission(address);
  if (Wire.endTransmission() != 0) {
    return false;
  }
  address_ = address;
  return true;
}

bool Mpu6050Sensor::writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Mpu6050Sensor::readRegisters(uint8_t reg, uint8_t* data, size_t length) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t received = Wire.requestFrom(address_, length, true);
  if (received != length) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t index = 0; index < length; ++index) {
    data[index] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool Mpu6050Sensor::readRaw(int16_t accel[3], int16_t gyro[3]) {
  uint8_t raw[14];
  if (!readRegisters(kRegAccelXoutH, raw, sizeof(raw))) {
    return false;
  }
  accel[0] = readBigEndianI16(&raw[0]);
  accel[1] = readBigEndianI16(&raw[2]);
  accel[2] = readBigEndianI16(&raw[4]);
  gyro[0] = readBigEndianI16(&raw[8]);
  gyro[1] = readBigEndianI16(&raw[10]);
  gyro[2] = readBigEndianI16(&raw[12]);
  return true;
}

bool Mpu6050Sensor::calibrateGyro() {
  constexpr size_t kSamples = 200;
  float sum[3] = {0.0f, 0.0f, 0.0f};
  size_t accepted = 0;

  for (size_t sample = 0; sample < kSamples; ++sample) {
    int16_t accel[3];
    int16_t gyro[3];
    if (readRaw(accel, gyro)) {
      for (size_t axis = 0; axis < 3; ++axis) sum[axis] += gyro[axis];
      ++accepted;
    }
    delay(5);
  }
  calibrationSamples_ = accepted;
  if (accepted == 0) return false;
  for (size_t axis = 0; axis < 3; ++axis) {
    gyroBias_[axis] = sum[axis] / static_cast<float>(accepted);
  }
  return true;
}
