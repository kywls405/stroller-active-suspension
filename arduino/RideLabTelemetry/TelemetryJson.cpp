#include "TelemetryJson.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

namespace {

class JsonWriter {
 public:
  JsonWriter(char* output, size_t capacity) : output_(output), capacity_(capacity) {
    if (capacity_ > 0) output_[0] = '\0';
  }

  void append(const char* format, ...) {
    if (!valid_ || length_ >= capacity_) return;
    va_list args;
    va_start(args, format);
    int written = vsnprintf(output_ + length_, capacity_ - length_, format, args);
    va_end(args);
    if (written < 0 || static_cast<size_t>(written) >= capacity_ - length_) {
      valid_ = false;
      if (capacity_ > 0) output_[capacity_ - 1] = '\0';
      return;
    }
    length_ += static_cast<size_t>(written);
  }

  void number(float value) {
    if (!isfinite(value)) append("null");
    else append("%.6f", static_cast<double>(value));
  }

  size_t size() const { return valid_ ? length_ : 0; }

 private:
  char* output_;
  size_t capacity_;
  size_t length_ = 0;
  bool valid_ = true;
};

void appendNull3(JsonWriter& writer) { writer.append("[null,null,null]"); }
void appendNull4(JsonWriter& writer) { writer.append("[null,null,null,null]"); }

void appendFloat3(JsonWriter& writer, const float values[3]) {
  writer.append("[");
  for (size_t index = 0; index < 3; ++index) {
    if (index) writer.append(",");
    writer.number(values[index]);
  }
  writer.append("]");
}

void appendFloat4(JsonWriter& writer, const float values[4]) {
  writer.append("[");
  for (size_t index = 0; index < 4; ++index) {
    if (index) writer.append(",");
    writer.number(values[index]);
  }
  writer.append("]");
}

void appendInt4(JsonWriter& writer, const int32_t values[4]) {
  writer.append("[%ld,%ld,%ld,%ld]",
                static_cast<long>(values[0]), static_cast<long>(values[1]),
                static_cast<long>(values[2]), static_cast<long>(values[3]));
}

void appendBool4(JsonWriter& writer, const bool values[4]) {
  writer.append("[%s,%s,%s,%s]",
                values[0] ? "true" : "false", values[1] ? "true" : "false",
                values[2] ? "true" : "false", values[3] ? "true" : "false");
}

}  // namespace

size_t buildTelemetryJson(char* output,
                          size_t capacity,
                          uint32_t sequence,
                          uint32_t arduinoTimeUs,
                          const Mpu6050Sensor::Sample& seat,
                          bool seatValid,
                          const Stm32TelemetryReceiver& stm32,
                          int32_t wifiRssiDbm,
                          const char* deviceId,
                          uint32_t stm32TimeoutMs) {
  JsonWriter writer(output, capacity);
  const bool stm32Fresh = stm32.fresh(stm32TimeoutMs);
  const Stm32TelemetryReceiver::Data& data = stm32.data();

  writer.append("{\"type\":\"stroller_telemetry\",\"schema_version\":1,");
  writer.append("\"device_id\":\"%s\",\"seq\":%lu,\"arduino_time_us\":%lu,",
                deviceId, static_cast<unsigned long>(sequence),
                static_cast<unsigned long>(arduinoTimeUs));
  if (stm32Fresh) writer.append("\"stm32_time_us\":%lu,", static_cast<unsigned long>(data.timestampUs));
  else writer.append("\"stm32_time_us\":null,");

  if (stm32Fresh) {
    writer.append("\"system\":{\"state\":%u,\"mode\":%u,\"fault\":%u},",
                  data.appState, data.controlMode, data.faultCode);
  } else {
    writer.append("\"system\":{\"state\":null,\"mode\":null,\"fault\":null},");
  }

  writer.append("\"chassis\":{\"accel_mps2\":");
  if (stm32Fresh) appendFloat3(writer, data.chassisAccel); else appendNull3(writer);
  writer.append(",\"gyro_rads\":");
  if (stm32Fresh) appendFloat3(writer, data.chassisGyro); else appendNull3(writer);
  writer.append(",\"rpy_deg\":null},");

  writer.append("\"seat\":{\"accel_mps2\":");
  if (seatValid) appendFloat3(writer, seat.accelMps2); else appendNull3(writer);
  writer.append(",\"gyro_rads\":");
  if (seatValid) appendFloat3(writer, seat.gyroRads); else appendNull3(writer);
  writer.append(",\"rpy_deg\":null},");

  writer.append("\"motors\":{\"duty\":");
  if (stm32Fresh) appendFloat4(writer, data.motorDuty); else appendNull4(writer);
  writer.append(",\"count\":");
  if (stm32Fresh) appendInt4(writer, data.encoderCount); else appendNull4(writer);
  writer.append(",\"speed_cps\":");
  if (stm32Fresh) appendFloat4(writer, data.encoderSpeedCps); else appendNull4(writer);
  writer.append(",\"target\":");
  if (stm32Fresh) appendInt4(writer, data.motorTarget); else appendNull4(writer);
  writer.append(",\"error\":");
  if (stm32Fresh) appendInt4(writer, data.positionError); else appendNull4(writer);
  writer.append(",\"enabled\":");
  if (stm32Fresh) appendBool4(writer, data.motorEnabled); else appendNull4(writer);
  writer.append(",\"limit_active\":");
  if (stm32Fresh) appendBool4(writer, data.limitActive); else appendNull4(writer);
  writer.append("},");

  if (stm32Fresh) {
    writer.append("\"timing\":{\"control_period_us\":%u,\"stm32_tx_drop_count\":%u},",
                  data.controlLoopUs, data.telemetryDropCount);
    writer.append("\"links\":{\"stm32_uart_ok\":true,\"stm32_packet_age_ms\":%lu,",
                  static_cast<unsigned long>(stm32.packetAgeMs()));
    writer.append("\"stm32_packet_loss\":%lu,\"wifi_rssi_dbm\":%ld}}",
                  static_cast<unsigned long>(stm32.packetLoss()),
                  static_cast<long>(wifiRssiDbm));
  } else {
    writer.append("\"timing\":{\"control_period_us\":null,\"stm32_tx_drop_count\":null},");
    writer.append("\"links\":{\"stm32_uart_ok\":false,\"stm32_packet_age_ms\":null,");
    writer.append("\"stm32_packet_loss\":null,\"wifi_rssi_dbm\":%ld}}",
                  static_cast<long>(wifiRssiDbm));
  }
  return writer.size();
}

