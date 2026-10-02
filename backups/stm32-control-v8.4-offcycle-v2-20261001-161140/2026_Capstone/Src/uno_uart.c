#include "uno_uart.h"

#include "app_config.h"
#include "app_main.h"
#include "control.h"
#include "debug_log.h"
#include "encoder.h"
#include "fault.h"
#include "motor.h"
#include "mpu6050.h"
#include "uno_uart_protocol.h"
#include "usart.h"

#include <limits.h>
#include <math.h>
#include <string.h>

static uint8_t telemetry_frame[UNO_TELEMETRY_FRAME_SIZE];
static uint8_t rx_frame[UNO_CONTROL_FRAME_SIZE];
static uint8_t rx_interrupt_byte;
static volatile uint32_t received_control_count;
static volatile uint32_t last_control_sequence;
static volatile uint32_t last_arduino_uptime_ms;
static volatile uint32_t rx_crc_error_count;
static volatile UnoControlCommand latest_control_command;
static uint32_t last_reported_control_count;
static uint32_t last_control_log_tick;
static bool last_reported_active;
static uint32_t rx_frame_index;
static volatile bool tx_busy;
static uint32_t sequence;
static uint32_t sent_frame_count;
static uint32_t drop_count;
static uint32_t last_tx_tick;
static bool uart_ready;

#define STANDARD_GRAVITY_MPS2_PER_MG            0.00980665f
#define RADIANS_PER_SECOND_PER_MDPS              0.00001745329252f

static uint16_t UNO_Crc16Update(uint16_t crc, uint8_t data)
{
  uint32_t bit;

  crc ^= (uint16_t)data << 8U;
  for (bit = 0U; bit < 8U; ++bit)
  {
    crc = ((crc & 0x8000U) != 0U) ?
        (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
  }
  return crc;
}

static void UNO_WriteU16(uint8_t *buffer, uint16_t value)
{
  buffer[0] = (uint8_t)value;
  buffer[1] = (uint8_t)(value >> 8U);
}

static void UNO_WriteU32(uint8_t *buffer, uint32_t value)
{
  buffer[0] = (uint8_t)value;
  buffer[1] = (uint8_t)(value >> 8U);
  buffer[2] = (uint8_t)(value >> 16U);
  buffer[3] = (uint8_t)(value >> 24U);
}

static void UNO_WriteI32(uint8_t *buffer, int32_t value)
{
  UNO_WriteU32(buffer, (uint32_t)value);
}

static void UNO_WriteFloat(uint8_t *buffer, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  UNO_WriteU32(buffer, bits);
}

static uint16_t UNO_ReadU16(const uint8_t *buffer)
{
  return (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8U);
}

static uint32_t UNO_ReadU32(const uint8_t *buffer)
{
  return (uint32_t)buffer[0] |
         ((uint32_t)buffer[1] << 8U) |
         ((uint32_t)buffer[2] << 16U) |
         ((uint32_t)buffer[3] << 24U);
}

static float UNO_ReadFloat(const uint8_t *buffer)
{
  uint32_t bits = UNO_ReadU32(buffer);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static bool UNO_ValidateControlFrame(void)
{
  uint16_t crc = 0xFFFFU;
  uint32_t index;
  uint32_t offset = 6U;
  UnoControlCommand decoded;

  if ((rx_frame[2] != UNO_PROTOCOL_VERSION) ||
      (rx_frame[3] != UNO_PACKET_ARDUINO_CONTROL) ||
      (UNO_ReadU16(&rx_frame[4]) != UNO_CONTROL_PAYLOAD_SIZE))
  {
    return false;
  }
  for (index = 2U; index < (6U + UNO_CONTROL_PAYLOAD_SIZE); ++index)
  {
    crc = UNO_Crc16Update(crc, rx_frame[index]);
  }
  if (crc != UNO_ReadU16(&rx_frame[6U + UNO_CONTROL_PAYLOAD_SIZE]))
  {
    return false;
  }

  memset(&decoded, 0, sizeof(decoded));
  decoded.sequence = UNO_ReadU32(&rx_frame[offset]); offset += 4U;
  decoded.arduino_uptime_ms = UNO_ReadU32(&rx_frame[offset]); offset += 4U;
  if (rx_frame[offset] > 1U || rx_frame[offset+1U] > 1U) { return false; }
  decoded.active_enabled = rx_frame[offset++] != 0U;
  decoded.seat_imu_valid = rx_frame[offset++] != 0U;
  decoded.autonomy_protocol = rx_frame[offset+1U] == UNO_CONTROL_AUTONOMY_MARKER;
  if (decoded.autonomy_protocol) {
    if ((rx_frame[offset] & ~UNO_CONTROL_OVERRIDE_FLAG) != 0U) { return false; }
    decoded.active_override_valid = (rx_frame[offset] & UNO_CONTROL_OVERRIDE_FLAG) != 0U;
    if (decoded.active_enabled && !decoded.active_override_valid) { return false; }
  } else {
    if (rx_frame[offset] != 0U || rx_frame[offset+1U] != 0U) { return false; }
    decoded.active_override_valid = true; /* Old OFF must never be ignored. */
  }
  offset += 2U;
  for (index = 0U; index < 3U; ++index)
  {
    decoded.seat_accel_mps2[index] = UNO_ReadFloat(&rx_frame[offset]);
    offset += 4U;
  }
  for (index = 0U; index < 3U; ++index)
  {
    decoded.seat_gyro_rads[index] = UNO_ReadFloat(&rx_frame[offset]);
    offset += 4U;
  }
  if (offset != (6U + UNO_CONTROL_PAYLOAD_SIZE)) { return false; }
  if (decoded.seat_imu_valid)
  {
    for (index = 0U; index < 3U; ++index)
    {
      if (!isfinite(decoded.seat_accel_mps2[index]) ||
          !isfinite(decoded.seat_gyro_rads[index]))
      {
        decoded.seat_imu_valid = false;
      }
    }
  }
  decoded.received_tick_ms = HAL_GetTick();
  decoded.valid = true;
  /* Runs only after CRC/schema validation. Never waits for the foreground
   * (or a stalled I2C transaction) to honor a web OFF for PD or ON for the
   * OFF bench cycle. Lost OFF authority/legacy frames revoke the bench owner.
   * A gateway reboot also revokes either owner. */
  bool gateway_reboot = latest_control_command.valid &&
      (int32_t)(decoded.arduino_uptime_ms-latest_control_command.arduino_uptime_ms) < 0;
  if ((BODY_WEB_PD_MODE != 0 && MotorDriver_IsWebControlActive() &&
       ((decoded.active_override_valid && !decoded.active_enabled) || gateway_reboot)) ||
      (MotorDriver_IsOffCycleActive() &&
       (decoded.active_enabled || !decoded.autonomy_protocol || !decoded.active_override_valid || gateway_reboot)))
  { MotorDriver_DisableAll(); }
  latest_control_command = decoded;
  last_control_sequence = decoded.sequence;
  last_arduino_uptime_ms = decoded.arduino_uptime_ms;
  /* A complete CRC-valid control frame proves that USART2 RX recovered. */
  Fault_Clear(FAULT_UART2_ERROR);
  if (received_control_count < UINT32_MAX) { ++received_control_count; }
  return true;
}

static void UNO_FeedRxByte(uint8_t byte)
{
  if (rx_frame_index == 0U)
  {
    if (byte == UNO_PROTOCOL_SOF_1)
    {
      rx_frame[0] = byte;
      rx_frame_index = 1U;
    }
    return;
  }
  if (rx_frame_index == 1U)
  {
    if (byte == UNO_PROTOCOL_SOF_2)
    {
      rx_frame[1] = byte;
      rx_frame_index = 2U;
    }
    else
    {
      rx_frame_index = (byte == UNO_PROTOCOL_SOF_1) ? 1U : 0U;
    }
    return;
  }

  rx_frame[rx_frame_index++] = byte;
  if (rx_frame_index == UNO_CONTROL_FRAME_SIZE)
  {
    if (!UNO_ValidateControlFrame() && (rx_crc_error_count < UINT32_MAX))
    {
      ++rx_crc_error_count;
    }
    rx_frame_index = 0U;
  }
}

static bool UNO_StartReceive(void)
{
  return HAL_UART_Receive_IT(&huart2, &rx_interrupt_byte, 1U) == HAL_OK;
}

static int32_t UNO_ClampInt64ToInt32(int64_t value)
{
  if (value > INT32_MAX) { return INT32_MAX; }
  if (value < INT32_MIN) { return INT32_MIN; }
  return (int32_t)value;
}

static void UNO_BuildTelemetryFrame(void)
{
  const Mpu6050Sample *imu = MPU6050_GetLatest();
  uint8_t *payload = &telemetry_frame[6];
  uint16_t crc = 0xFFFFU;
  uint32_t offset = 0U;
  uint32_t index;

  telemetry_frame[0] = UNO_PROTOCOL_SOF_1;
  telemetry_frame[1] = UNO_PROTOCOL_SOF_2;
  telemetry_frame[2] = UNO_PROTOCOL_VERSION;
  telemetry_frame[3] = UNO_PACKET_STM32_TELEMETRY;
  UNO_WriteU16(&telemetry_frame[4], UNO_TELEMETRY_PAYLOAD_SIZE);

  UNO_WriteU32(&payload[offset], sequence); offset += 4U;
  UNO_WriteU32(&payload[offset], HAL_GetTick() * 1000UL); offset += 4U;
  payload[offset++] = (uint8_t)App_GetState();
  payload[offset++] = (uint8_t)Control_GetMode();
  UNO_WriteU16(&payload[offset], Fault_GetTelemetryFlags()); offset += 2U;

  for (index = 0U; index < 3U; ++index)
  {
    UNO_WriteFloat(&payload[offset],
                   ((imu != NULL) && imu->valid) ?
                   ((float)imu->accel_mg[index] *
                    STANDARD_GRAVITY_MPS2_PER_MG) : NAN);
    offset += 4U;
  }
  for (index = 0U; index < 3U; ++index)
  {
    UNO_WriteFloat(&payload[offset],
                   ((imu != NULL) && imu->valid) ?
                   ((float)imu->gyro_mdps[index] *
                    RADIANS_PER_SECOND_PER_MDPS) : NAN);
    offset += 4U;
  }
  /* RPY is reserved for a future validated attitude estimator. */
  for (index = 0U; index < 3U; ++index)
  {
    UNO_WriteFloat(&payload[offset], 0.0f); offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorState *motor = MotorDriver_GetState((MotorId)index);
    UNO_WriteFloat(&payload[offset],
                   (motor != NULL) ? motor->applied_command : 0.0f);
    offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    UNO_WriteI32(&payload[offset],
                 UNO_ClampInt64ToInt32(Encoder_GetRelativeCount((MotorId)index)));
    offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    UNO_WriteFloat(&payload[offset],
                   Encoder_GetSpeedCountsPerSecond((MotorId)index));
    offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    UNO_WriteI32(&payload[offset],
                 UNO_ClampInt64ToInt32(Control_GetPositionTarget((MotorId)index)));
    offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    int64_t error = Control_GetPositionTarget((MotorId)index) -
                    Encoder_GetRelativeCount((MotorId)index);
    UNO_WriteI32(&payload[offset], UNO_ClampInt64ToInt32(error));
    offset += 4U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    payload[offset++] = MotorDriver_IsEnabled((MotorId)index) ? 1U : 0U;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorConfig *config = MotorDriver_GetConfig((MotorId)index);
    int64_t position = Encoder_GetRelativeCount((MotorId)index);
    payload[offset++] = ((config != NULL) && config->limits_enabled &&
                         ((position <= config->position_min_count) ||
                          (position >= config->position_max_count))) ? 1U : 0U;
  }
  /* Keep the wire layout, but report the measured scheduler interval. */
  UNO_WriteU16(&payload[offset],
      App_GetLastControlIntervalUs() > UINT16_MAX ? UINT16_MAX :
      (uint16_t)App_GetLastControlIntervalUs());
  offset += 2U;
  UNO_WriteU16(&payload[offset],
               (drop_count > UINT16_MAX) ? UINT16_MAX : (uint16_t)drop_count);
  offset += 2U;

  if (offset != UNO_TELEMETRY_PAYLOAD_SIZE)
  {
    Fault_Set(FAULT_INTERNAL_STATE);
  }
  for (index = 2U; index < (6U + UNO_TELEMETRY_PAYLOAD_SIZE); ++index)
  {
    crc = UNO_Crc16Update(crc, telemetry_frame[index]);
  }
  UNO_WriteU16(&telemetry_frame[6U + UNO_TELEMETRY_PAYLOAD_SIZE], crc);
}

bool UNO_UART_Init(void)
{
  memset(telemetry_frame, 0, sizeof(telemetry_frame));
  memset(rx_frame, 0, sizeof(rx_frame));
  rx_interrupt_byte = 0U;
  received_control_count = 0U;
  last_control_sequence = 0U;
  last_arduino_uptime_ms = 0U;
  rx_crc_error_count = 0U;
  memset((void *)&latest_control_command, 0, sizeof(latest_control_command));
  last_reported_control_count = 0U;
  last_control_log_tick = HAL_GetTick();
  last_reported_active = false;
  rx_frame_index = 0U;
  tx_busy = false;
  sequence = 0U;
  sent_frame_count = 0U;
  drop_count = 0U;
  last_tx_tick = HAL_GetTick();
  uart_ready = (huart2.Instance == USART2) &&
               ((huart2.Init.Mode & UART_MODE_TX) != 0U) &&
               ((huart2.Init.Mode & UART_MODE_RX) != 0U);
  if (uart_ready)
  {
    uart_ready = UNO_StartReceive();
  }
  if (!uart_ready)
  {
    Fault_Set(FAULT_UART2_ERROR);
  }
  return uart_ready;
}

void UNO_UART_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t control_count = received_control_count;

  if ((control_count != last_reported_control_count) &&
      (((now - last_control_log_tick) >= 1000U) ||
       (latest_control_command.active_enabled != last_reported_active)))
  {
    last_reported_control_count = control_count;
    last_control_log_tick = now;
    last_reported_active = latest_control_command.active_enabled;
    DebugLog_Printf(
        "[UNO RX] CTRL seq=%lu active=%u seat=%u count=%lu crc_err=%lu\r\n",
        (unsigned long)last_control_sequence,
        latest_control_command.active_enabled ? 1U : 0U,
        latest_control_command.seat_imu_valid ? 1U : 0U,
        (unsigned long)control_count,
        (unsigned long)rx_crc_error_count);
  }

  if (!uart_ready || ((now - last_tx_tick) < UNO_TELEMETRY_PERIOD_MS))
  {
    return;
  }
  last_tx_tick = now;
  if (tx_busy)
  {
    if (drop_count < UINT32_MAX) { ++drop_count; }
    Fault_Set(FAULT_UNO_TX_DROP);
    return;
  }

  UNO_BuildTelemetryFrame();
  tx_busy = true;
  if (HAL_UART_Transmit_DMA(&huart2,
                            telemetry_frame,
                            UNO_TELEMETRY_FRAME_SIZE) != HAL_OK)
  {
    tx_busy = false;
    Fault_Set(FAULT_UART2_ERROR);
    return;
  }
  ++sequence;
}

void UNO_UART_OnTxComplete(void)
{
  tx_busy = false;
  if (sent_frame_count < UINT32_MAX) { ++sent_frame_count; }
  Fault_Clear(FAULT_UNO_TX_DROP);
}

void UNO_UART_OnRxComplete(void)
{
  UNO_FeedRxByte(rx_interrupt_byte);
  if (!UNO_StartReceive())
  {
    Fault_Set(FAULT_UART2_ERROR);
  }
}

void UNO_UART_OnError(void)
{
  tx_busy = false;
  rx_frame_index = 0U;
  Fault_Set(FAULT_UART2_ERROR);
  (void)UNO_StartReceive();
}

bool UNO_UART_IsReady(void) { return uart_ready; }
uint32_t UNO_UART_GetSequence(void) { return sequence; }
uint32_t UNO_UART_GetSentFrameCount(void) { return sent_frame_count; }
uint32_t UNO_UART_GetDropCount(void) { return drop_count; }
uint32_t UNO_UART_GetReceivedPingCount(void) { return received_control_count; }
uint32_t UNO_UART_GetLastPingSequence(void) { return last_control_sequence; }
uint32_t UNO_UART_GetLastArduinoUptimeMs(void)
{
  return last_arduino_uptime_ms;
}
uint32_t UNO_UART_GetRxCrcErrorCount(void) { return rx_crc_error_count; }
uint32_t UNO_UART_GetReceivedControlCount(void)
{
  return received_control_count;
}

bool UNO_UART_GetControlCommand(UnoControlCommand *command)
{
  uint32_t primask;

  if (command == NULL) { return false; }
  primask = __get_PRIMASK();
  __disable_irq();
  memcpy(command, (const void *)&latest_control_command, sizeof(*command));
  if (primask == 0U) { __enable_irq(); }
  return command->valid;
}

bool UNO_UART_IsControlFresh(uint32_t timeout_ms)
{
  UnoControlCommand command;
  return UNO_UART_GetControlCommand(&command) &&
         ((HAL_GetTick() - command.received_tick_ms) <= timeout_ms);
}
