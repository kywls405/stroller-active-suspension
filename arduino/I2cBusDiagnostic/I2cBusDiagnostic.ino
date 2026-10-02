#include <Arduino.h>
#include <Wire.h>

namespace {

void printBus(const __FlashStringHelper* stage) {
  Serial.print(F("[I2C] "));
  Serial.print(stage);
  Serial.print(F(" SDA(pin="));
  Serial.print(SDA);
  Serial.print(F(")="));
  Serial.print(digitalRead(SDA) == HIGH ? F("HIGH") : F("LOW"));
  Serial.print(F(" SCL(pin="));
  Serial.print(SCL);
  Serial.print(F(")="));
  Serial.println(digitalRead(SCL) == HIGH ? F("HIGH") : F("LOW"));
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println(F("\n=== UNO R4 / GY-521 I2C DIAGNOSTIC ==="));
  Serial.println(F("Wiring: SDA->A4/SDA, SCL->A5/SCL, AD0->GND"));

  // Do not enable the UNO R4's 5 V internal pull-ups. The powered GY-521
  // should pull both I2C lines high externally.
  pinMode(SDA, INPUT);
  pinMode(SCL, INPUT);
  delay(200);
  printBus(F("before Wire.begin"));

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  delay(200);
  printBus(F("after Wire.begin"));

  Wire.beginTransmission(0x68);
  const uint8_t result68 = Wire.endTransmission();
  Serial.print(F("[I2C] probe 0x68 result="));
  Serial.println(result68);
  printBus(F("after probe 0x68"));

  if (result68 == 0) {
    Wire.beginTransmission(0x68);
    Wire.write(0x75);  // WHO_AM_I register
    const uint8_t pointerResult = Wire.endTransmission(true);
    Serial.print(F("[I2C] select WHO_AM_I result="));
    Serial.println(pointerResult);
    printBus(F("after selecting WHO_AM_I"));

    delayMicroseconds(100);
    const size_t received = Wire.requestFrom(static_cast<uint8_t>(0x68),
                                             static_cast<uint8_t>(1),
                                             static_cast<uint8_t>(true));
    Serial.print(F("[I2C] WHO_AM_I bytes="));
    Serial.print(received);
    if (received == 1 && Wire.available()) {
      const uint8_t whoAmI = static_cast<uint8_t>(Wire.read());
      Serial.print(F(" value=0x"));
      if (whoAmI < 0x10) Serial.print('0');
      Serial.print(whoAmI, HEX);
    }
    Serial.println();
    printBus(F("after reading WHO_AM_I"));
  }

  Serial.println(F("[I2C] test complete; press RESET to repeat"));
}

void loop() {
}
