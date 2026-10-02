#include "Stm32Telemetry.h"

#include <math.h>
#include <string.h>

namespace {
constexpr uint8_t kSof1 = 0xA5;
constexpr uint8_t kSof2 = 0x5A;
constexpr uint8_t kVersion = 0x01;
constexpr uint8_t kTelemetryType = 0x10;
constexpr uint8_t kControlType = 0x20;
constexpr uint16_t kPayloadSize = 140;
constexpr size_t kFrameSize = 148;
constexpr uint16_t kControlPayloadSize = 36;
constexpr size_t kControlFrameSize = 44;
}  // namespace

void Stm32TelemetryReceiver::poll(Stream& serial) {
  while (serial.available() > 0) {
    int value = serial.read();
    if (value >= 0) feed(static_cast<uint8_t>(value));
  }
}

bool Stm32TelemetryReceiver::fresh(uint32_t timeoutMs) const {
  return hasFrame_ && static_cast<uint32_t>(millis() - lastFrameMs_) <= timeoutMs;
}

uint32_t Stm32TelemetryReceiver::packetAgeMs() const {
  return hasFrame_ ? static_cast<uint32_t>(millis() - lastFrameMs_) : UINT32_MAX;
}

void Stm32TelemetryReceiver::feed(uint8_t byte) {
  if (frameIndex_ == 0) {
    if (byte == kSof1) {
      frame_[0] = byte;
      frameIndex_ = 1;
    }
    return;
  }
  if (frameIndex_ == 1) {
    if (byte == kSof2) {
      frame_[1] = byte;
      frameIndex_ = 2;
    } else {
      frameIndex_ = (byte == kSof1) ? 1 : 0;
    }
    return;
  }

  frame_[frameIndex_++] = byte;
  if (frameIndex_ == kFrameSize) {
    if (!validateAndDecode()) ++crcErrorCount_;
    frameIndex_ = 0;
  }
}

bool Stm32TelemetryReceiver::validateAndDecode() {
  if (frame_[2] != kVersion || frame_[3] != kTelemetryType ||
      readU16(&frame_[4]) != kPayloadSize) {
    return false;
  }

  uint16_t crc = 0xFFFF;
  for (size_t index = 2; index <= 145; ++index) {
    crc = crc16Update(crc, frame_[index]);
  }
  if (crc != readU16(&frame_[146])) {
    return false;
  }

  const uint8_t* payload = &frame_[6];
  size_t offset = 0;
  Data decoded;
  decoded.sequence = readU32(&payload[offset]); offset += 4;
  decoded.timestampUs = readU32(&payload[offset]); offset += 4;
  decoded.appState = payload[offset++];
  decoded.controlMode = payload[offset++];
  decoded.faultCode = readU16(&payload[offset]); offset += 2;
  for (size_t axis = 0; axis < 3; ++axis) {
    decoded.chassisAccel[axis] = readFloat(&payload[offset]); offset += 4;
  }
  for (size_t axis = 0; axis < 3; ++axis) {
    decoded.chassisGyro[axis] = readFloat(&payload[offset]); offset += 4;
  }
  offset += 12;  // chassis RPY is reserved and not exposed as a real measurement.
  for (size_t motor = 0; motor < 4; ++motor) {
    decoded.motorDuty[motor] = readFloat(&payload[offset]); offset += 4;
  }
  for (size_t motor = 0; motor < 4; ++motor) {
    decoded.encoderCount[motor] = readI32(&payload[offset]); offset += 4;
  }
  for (size_t motor = 0; motor < 4; ++motor) {
    decoded.encoderSpeedCps[motor] = readFloat(&payload[offset]); offset += 4;
  }
  for (size_t motor = 0; motor < 4; ++motor) {
    decoded.motorTarget[motor] = readI32(&payload[offset]); offset += 4;
  }
  for (size_t motor = 0; motor < 4; ++motor) {
    decoded.positionError[motor] = readI32(&payload[offset]); offset += 4;
  }
  for (size_t motor = 0; motor < 4; ++motor) decoded.motorEnabled[motor] = payload[offset++] != 0;
  for (size_t motor = 0; motor < 4; ++motor) decoded.limitActive[motor] = payload[offset++] != 0;
  decoded.controlLoopUs = readU16(&payload[offset]); offset += 2;
  decoded.telemetryDropCount = readU16(&payload[offset]); offset += 2;
  if (offset != kPayloadSize) return false;

  if (hasFrame_) {
    uint32_t expected = data_.sequence + 1U;
    uint32_t gap = decoded.sequence - expected;
    if (gap < 0x80000000UL) packetLoss_ += gap;
  }
  data_ = decoded;
  hasFrame_ = true;
  lastFrameMs_ = millis();
  return true;
}

uint16_t Stm32TelemetryReceiver::crc16Update(uint16_t crc, uint8_t data) {
  crc ^= static_cast<uint16_t>(data) << 8;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                          : static_cast<uint16_t>(crc << 1U);
  }
  return crc;
}

uint16_t Stm32TelemetryReceiver::readU16(const uint8_t* data) {
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t Stm32TelemetryReceiver::readU32(const uint8_t* data) {
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) |
         (static_cast<uint32_t>(data[3]) << 24);
}

int32_t Stm32TelemetryReceiver::readI32(const uint8_t* data) {
  return static_cast<int32_t>(readU32(data));
}

float Stm32TelemetryReceiver::readFloat(const uint8_t* data) {
  uint32_t bits = readU32(data);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

bool Stm32CommandSender::sendControl(Stream& serial,
                                     bool activeEnabled,
                                     bool seatImuValid,
                                     const float seatAccelMps2[3],
                                     const float seatGyroRads[3],
                                     bool explicitOverride) {
  uint8_t frame[kControlFrameSize];
  uint16_t crc = 0xFFFF;
  size_t offset = 6;

  frame[0] = kSof1;
  frame[1] = kSof2;
  frame[2] = kVersion;
  frame[3] = kControlType;
  writeU16(&frame[4], kControlPayloadSize);
  writeU32(&frame[offset], sequence_); offset += 4;
  writeU32(&frame[offset], millis()); offset += 4;
  frame[offset++] = activeEnabled ? 1U : 0U;
  frame[offset++] = seatImuValid ? 1U : 0U;
  frame[offset++] = explicitOverride ? 0x01U : 0x00U;
  frame[offset++] = 0xA7U; // v7 AUTO/explicit override, frame size/CRC unchanged.
  for (size_t axis = 0; axis < 3; ++axis) {
    writeFloat(&frame[offset], seatImuValid ? seatAccelMps2[axis] : NAN);
    offset += 4;
  }
  for (size_t axis = 0; axis < 3; ++axis) {
    writeFloat(&frame[offset], seatImuValid ? seatGyroRads[axis] : NAN);
    offset += 4;
  }
  if (offset != 6U + kControlPayloadSize) return false;
  for (size_t index = 2; index < offset; ++index) {
    crc = crc16Update(crc, frame[index]);
  }
  writeU16(&frame[offset], crc);

  if (serial.write(frame, sizeof(frame)) != sizeof(frame)) return false;
  ++sequence_;
  return true;
}

uint16_t Stm32CommandSender::crc16Update(uint16_t crc, uint8_t data) {
  crc ^= static_cast<uint16_t>(data) << 8;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                          : static_cast<uint16_t>(crc << 1U);
  }
  return crc;
}

void Stm32CommandSender::writeU16(uint8_t* data, uint16_t value) {
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
}

void Stm32CommandSender::writeU32(uint8_t* data, uint32_t value) {
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
  data[2] = static_cast<uint8_t>(value >> 16);
  data[3] = static_cast<uint8_t>(value >> 24);
}

void Stm32CommandSender::writeFloat(uint8_t* data, float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  writeU32(data, bits);
}
