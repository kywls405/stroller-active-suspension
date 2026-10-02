#include <Wire.h>

namespace {

constexpr uint8_t kAddressLow = 0x68;
constexpr uint8_t kAddressHigh = 0x69;

constexpr uint8_t kRegSampleRateDivider = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPowerManagement1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr float kAccelScale = 16384.0f;  // +/-2 g
constexpr float kGyroScale = 131.0f;     // +/-250 degrees/s
constexpr uint32_t kPrintPeriodMs = 100; // 10 Hz

uint8_t mpuAddress = 0;
uint32_t lastPrintMs = 0;
uint32_t lastRetryMs = 0;

bool deviceResponds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

uint8_t findMpu6050() {
  if (deviceResponds(kAddressLow)) return kAddressLow;
  if (deviceResponds(kAddressHigh)) return kAddressHigh;
  return 0;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t startRegister, uint8_t* data, size_t length) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(startRegister);
  if (Wire.endTransmission(false) != 0) return false;

  const size_t received = Wire.requestFrom(mpuAddress, length, true);
  if (received != length) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (size_t i = 0; i < length; ++i) {
    data[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool readRegister(uint8_t reg, uint8_t& value) {
  return readRegisters(reg, &value, 1);
}

bool initializeMpu6050() {
  mpuAddress = findMpu6050();
  if (mpuAddress == 0) return false;

  // Wake the MPU6050 and use the X-axis gyro PLL as its clock source.
  if (!writeRegister(kRegPowerManagement1, 0x01)) return false;
  delay(100);

  // 1 kHz / (1 + 9) = 100 Hz internal sample rate.
  if (!writeRegister(kRegSampleRateDivider, 9)) return false;
  if (!writeRegister(kRegConfig, 0x03)) return false;       // DLPF ~44 Hz
  if (!writeRegister(kRegGyroConfig, 0x00)) return false;  // +/-250 deg/s
  if (!writeRegister(kRegAccelConfig, 0x00)) return false; // +/-2 g

  uint8_t whoAmI = 0;
  if (!readRegister(kRegWhoAmI, whoAmI)) return false;

  Serial.print(F("[MPU6050] connected: address=0x"));
  Serial.print(mpuAddress, HEX);
  Serial.print(F(", WHO_AM_I=0x"));
  Serial.println(whoAmI, HEX);
  Serial.println(F("AX[g]\tAY[g]\tAZ[g]\tGX[dps]\tGY[dps]\tGZ[dps]\tTEMP[C]"));
  return true;
}

int16_t toInt16(uint8_t highByte, uint8_t lowByte) {
  return static_cast<int16_t>(
      (static_cast<uint16_t>(highByte) << 8) | lowByte);
}

void printMpu6050Sample() {
  uint8_t data[14];
  if (!readRegisters(kRegAccelXoutH, data, sizeof(data))) {
    Serial.println(F("[ERROR] MPU6050 read failed; reconnecting..."));
    mpuAddress = 0;
    return;
  }

  const int16_t rawAx = toInt16(data[0], data[1]);
  const int16_t rawAy = toInt16(data[2], data[3]);
  const int16_t rawAz = toInt16(data[4], data[5]);
  const int16_t rawTemp = toInt16(data[6], data[7]);
  const int16_t rawGx = toInt16(data[8], data[9]);
  const int16_t rawGy = toInt16(data[10], data[11]);
  const int16_t rawGz = toInt16(data[12], data[13]);

  const float ax = rawAx / kAccelScale;
  const float ay = rawAy / kAccelScale;
  const float az = rawAz / kAccelScale;
  const float gx = rawGx / kGyroScale;
  const float gy = rawGy / kGyroScale;
  const float gz = rawGz / kGyroScale;
  const float temperatureC = rawTemp / 340.0f + 36.53f;

  Serial.print(ax, 3);
  Serial.print('\t');
  Serial.print(ay, 3);
  Serial.print('\t');
  Serial.print(az, 3);
  Serial.print('\t');
  Serial.print(gx, 2);
  Serial.print('\t');
  Serial.print(gy, 2);
  Serial.print('\t');
  Serial.print(gz, 2);
  Serial.print('\t');
  Serial.println(temperatureC, 2);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  Wire.setClock(400000);

  Serial.println(F("\n[BOOT] MPU6050 serial test"));
  Serial.println(F("Wiring: VCC=5V, GND=GND, SDA=A4, SCL=A5"));

  if (!initializeMpu6050()) {
    Serial.println(F("[ERROR] MPU6050 not found at I2C address 0x68 or 0x69"));
  }
}

void loop() {
  const uint32_t now = millis();

  if (mpuAddress == 0) {
    if (static_cast<uint32_t>(now - lastRetryMs) >= 1000) {
      lastRetryMs = now;
      Serial.println(F("[MPU6050] retrying..."));
      initializeMpu6050();
    }
    return;
  }

  if (static_cast<uint32_t>(now - lastPrintMs) >= kPrintPeriodMs) {
    lastPrintMs = now;
    printMpu6050Sample();
  }
}
