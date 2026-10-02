#include <Arduino.h>

namespace {

constexpr uint8_t kSdaPin = 2;
constexpr uint8_t kSclPin = 3;
constexpr uint16_t kHalfPeriodUs = 10;

void driveLow(uint8_t pin) {
  digitalWrite(pin, LOW);
  pinMode(pin, OUTPUT);
}

void releaseLine(uint8_t pin) {
  // Use only the GY-521's external pull-ups; do not enable a 5 V pull-up.
  pinMode(pin, INPUT);
}

bool waitHigh(uint8_t pin) {
  const uint32_t startedUs = micros();
  while (digitalRead(pin) == LOW) {
    if (static_cast<uint32_t>(micros() - startedUs) > 2000U) return false;
  }
  return true;
}

void printBus(const __FlashStringHelper* stage) {
  Serial.print(F("[SOFT-I2C] "));
  Serial.print(stage);
  Serial.print(F(" SDA(D2)="));
  Serial.print(digitalRead(kSdaPin) == HIGH ? F("HIGH") : F("LOW"));
  Serial.print(F(" SCL(D3)="));
  Serial.println(digitalRead(kSclPin) == HIGH ? F("HIGH") : F("LOW"));
}

bool startCondition() {
  releaseLine(kSdaPin);
  releaseLine(kSclPin);
  delayMicroseconds(kHalfPeriodUs);
  if (!waitHigh(kSdaPin) || !waitHigh(kSclPin)) return false;

  driveLow(kSdaPin);
  delayMicroseconds(kHalfPeriodUs);
  driveLow(kSclPin);
  delayMicroseconds(kHalfPeriodUs);
  return true;
}

void stopCondition() {
  driveLow(kSdaPin);
  delayMicroseconds(kHalfPeriodUs);
  releaseLine(kSclPin);
  waitHigh(kSclPin);
  delayMicroseconds(kHalfPeriodUs);
  releaseLine(kSdaPin);
  delayMicroseconds(kHalfPeriodUs);
}

bool writeByte(uint8_t value) {
  for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
    if ((value & mask) != 0) releaseLine(kSdaPin);
    else driveLow(kSdaPin);
    delayMicroseconds(kHalfPeriodUs);

    releaseLine(kSclPin);
    if (!waitHigh(kSclPin)) return false;
    delayMicroseconds(kHalfPeriodUs);
    driveLow(kSclPin);
    delayMicroseconds(kHalfPeriodUs);
  }

  releaseLine(kSdaPin);
  delayMicroseconds(kHalfPeriodUs);
  releaseLine(kSclPin);
  if (!waitHigh(kSclPin)) return false;
  delayMicroseconds(kHalfPeriodUs);
  const bool acknowledged = digitalRead(kSdaPin) == LOW;
  driveLow(kSclPin);
  delayMicroseconds(kHalfPeriodUs);
  return acknowledged;
}

uint8_t readByte(bool acknowledge) {
  uint8_t value = 0;
  releaseLine(kSdaPin);
  for (uint8_t bit = 0; bit < 8; ++bit) {
    value <<= 1;
    releaseLine(kSclPin);
    waitHigh(kSclPin);
    delayMicroseconds(kHalfPeriodUs);
    if (digitalRead(kSdaPin) == HIGH) value |= 1;
    driveLow(kSclPin);
    delayMicroseconds(kHalfPeriodUs);
  }

  if (acknowledge) driveLow(kSdaPin);
  else releaseLine(kSdaPin);
  releaseLine(kSclPin);
  waitHigh(kSclPin);
  delayMicroseconds(kHalfPeriodUs);
  driveLow(kSclPin);
  releaseLine(kSdaPin);
  delayMicroseconds(kHalfPeriodUs);
  return value;
}

bool readWhoAmI(uint8_t& whoAmI) {
  if (!startCondition()) return false;
  if (!writeByte(0x68U << 1)) {
    stopCondition();
    return false;
  }
  if (!writeByte(0x75)) {
    stopCondition();
    return false;
  }
  if (!startCondition()) {
    stopCondition();
    return false;
  }
  if (!writeByte((0x68U << 1) | 1U)) {
    stopCondition();
    return false;
  }
  whoAmI = readByte(false);
  stopCondition();
  return true;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println(F("\n=== GY-521 SOFTWARE I2C DIAGNOSTIC ==="));
  Serial.println(F("Move GY-521 SDA to D2 and SCL to D3; keep AD0 on GND."));

  releaseLine(kSdaPin);
  releaseLine(kSclPin);
  delay(200);
  printBus(F("idle"));

  uint8_t whoAmI = 0;
  if (readWhoAmI(whoAmI)) {
    Serial.print(F("[SOFT-I2C] address 0x68 ACK, WHO_AM_I=0x"));
    if (whoAmI < 0x10) Serial.print('0');
    Serial.println(whoAmI, HEX);
  } else {
    Serial.println(F("[SOFT-I2C] address 0x68 did not ACK"));
  }
  printBus(F("finished"));
  Serial.println(F("[SOFT-I2C] test complete; power-cycle to repeat"));
}

void loop() {
}
