#include "LocalWebSocket.h"

#include <string.h>

bool LocalWebSocket::begin(const char* host, uint16_t port, const char* path) {
  stop();
  lastHttpStatus_ = 0;
  if (!client_.connect(host, port)) return false;

  client_.print(F("GET "));
  client_.print(path);
  client_.println(F(" HTTP/1.1"));
  client_.print(F("Host: "));
  client_.print(host);
  client_.print(':');
  client_.println(port);
  client_.println(F("Upgrade: websocket"));
  client_.println(F("Connection: Upgrade"));
  client_.println(F("Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ=="));
  client_.println(F("Sec-WebSocket-Version: 13"));
  client_.println();

  const uint32_t deadline = millis() + 2500U;
  char line[96];
  if (!readHttpLine(line, sizeof(line), deadline)) {
    stop();
    return false;
  }
  const char* statusStart = strchr(line, ' ');
  if (statusStart != nullptr) lastHttpStatus_ = atoi(statusStart + 1);

  do {
    if (!readHttpLine(line, sizeof(line), deadline)) {
      stop();
      return false;
    }
  } while (line[0] != '\0');

  if (lastHttpStatus_ != 101) {
    stop();
    return false;
  }
  resetRx();
  return true;
}

bool LocalWebSocket::sendText(const char* text, size_t length) {
  return sendFrame(0x1, reinterpret_cast<const uint8_t*>(text), length);
}

bool LocalWebSocket::readText(char* output, size_t capacity) {
  if (!rxTextReady_ || output == nullptr || capacity == 0) return false;
  size_t count = min(rxTextLength_, capacity - 1U);
  memcpy(output, rxControlPayload_, count);
  output[count] = '\0';
  rxTextReady_ = false;
  rxTextLength_ = 0;
  return true;
}

void LocalWebSocket::poll() {
  while (client_.available() > 0) {
    int incoming = client_.read();
    if (incoming < 0) break;
    uint8_t byte = static_cast<uint8_t>(incoming);

    switch (rxState_) {
      case RxState::kHeader1:
        rxOpcode_ = byte & 0x0F;
        rxState_ = RxState::kHeader2;
        break;
      case RxState::kHeader2: {
        rxMasked_ = (byte & 0x80U) != 0;
        uint8_t shortLength = byte & 0x7FU;
        rxLength_ = 0;
        rxRead_ = 0;
        rxMaskRead_ = 0;
        rxExtendedRead_ = 0;
        if (shortLength < 126) {
          rxLength_ = shortLength;
          if (rxMasked_) rxState_ = RxState::kMask;
          else beginPayload();
        } else {
          rxExtendedExpected_ = (shortLength == 126) ? 2 : 8;
          rxState_ = RxState::kExtendedLength;
        }
        break;
      }
      case RxState::kExtendedLength:
        rxExtended_[rxExtendedRead_++] = byte;
        if (rxExtendedRead_ == rxExtendedExpected_) {
          for (uint8_t index = 0; index < rxExtendedExpected_; ++index) {
            rxLength_ = (rxLength_ << 8) | rxExtended_[index];
          }
          if (rxMasked_) rxState_ = RxState::kMask;
          else beginPayload();
        }
        break;
      case RxState::kMask:
        rxMask_[rxMaskRead_++] = byte;
        if (rxMaskRead_ == 4) beginPayload();
        break;
      case RxState::kPayload: {
        uint8_t decoded = rxMasked_ ? static_cast<uint8_t>(byte ^ rxMask_[rxRead_ % 4]) : byte;
        if (rxRead_ < sizeof(rxControlPayload_)) rxControlPayload_[rxRead_] = decoded;
        ++rxRead_;
        if (rxRead_ >= rxLength_) finishFrame();
        break;
      }
    }
  }

  if (!client_.connected() && client_.available() == 0) resetRx();
}

void LocalWebSocket::stop() {
  client_.stop();
  rxTextReady_ = false;
  rxTextLength_ = 0;
  resetRx();
}

bool LocalWebSocket::connected() {
  return client_.connected();
}

bool LocalWebSocket::sendFrame(uint8_t opcode, const uint8_t* payload, size_t length) {
  if (!connected() || length > 0xFFFFU) return false;

  uint8_t header[4];
  size_t headerLength = 0;
  header[headerLength++] = 0x80U | (opcode & 0x0FU);
  if (length < 126U) {
    header[headerLength++] = 0x80U | static_cast<uint8_t>(length);
  } else {
    header[headerLength++] = 0x80U | 126U;
    header[headerLength++] = static_cast<uint8_t>(length >> 8);
    header[headerLength++] = static_cast<uint8_t>(length);
  }
  if (client_.write(header, headerLength) != headerLength) return false;

  uint8_t mask[4];
  for (uint8_t index = 0; index < 4; ++index) mask[index] = static_cast<uint8_t>(random(1, 256));
  if (client_.write(mask, sizeof(mask)) != sizeof(mask)) return false;

  uint8_t chunk[96];
  size_t offset = 0;
  while (offset < length) {
    size_t count = min(sizeof(chunk), length - offset);
    for (size_t index = 0; index < count; ++index) {
      chunk[index] = payload[offset + index] ^ mask[(offset + index) % 4];
    }
    if (client_.write(chunk, count) != count) return false;
    offset += count;
  }
  return true;
}

bool LocalWebSocket::readHttpLine(char* buffer, size_t capacity, uint32_t deadlineMs) {
  size_t length = 0;
  while (static_cast<int32_t>(deadlineMs - millis()) > 0) {
    while (client_.available() > 0) {
      int value = client_.read();
      if (value < 0) continue;
      char character = static_cast<char>(value);
      if (character == '\n') {
        buffer[length] = '\0';
        return true;
      }
      if (character != '\r' && length + 1 < capacity) buffer[length++] = character;
    }
    if (!client_.connected()) break;
    delay(1);
  }
  buffer[0] = '\0';
  return false;
}

void LocalWebSocket::beginPayload() {
  if (rxLength_ == 0) finishFrame();
  else rxState_ = RxState::kPayload;
}

void LocalWebSocket::finishFrame() {
  if (rxOpcode_ == 0x1 && rxLength_ <= sizeof(rxControlPayload_)) {
    rxTextLength_ = static_cast<size_t>(rxLength_);
    rxTextReady_ = true;
  } else if (rxOpcode_ == 0x9 && rxLength_ <= sizeof(rxControlPayload_)) {
    sendFrame(0xA, rxControlPayload_, static_cast<size_t>(rxLength_));
  } else if (rxOpcode_ == 0x8) {
    client_.stop();
  }
  resetRx();
}

void LocalWebSocket::resetRx() {
  rxState_ = RxState::kHeader1;
  rxOpcode_ = 0;
  rxMasked_ = false;
  rxLength_ = 0;
  rxRead_ = 0;
  rxExtendedExpected_ = 0;
  rxExtendedRead_ = 0;
  rxMaskRead_ = 0;
}
