/* Real UART parser + real driver with mock GPIO/timers/UART, no board access. */
#define main driver_test_main
#include "test_motor_response.c"
#undef main
#define __USART_H__
#include "app_main.h"
#include "control.h"
#include "debug_log.h"
#include "encoder.h"
#include "mpu6050.h"
#include "uno_uart_protocol.h"
#include <string.h>

typedef struct { void *Instance; struct { uint32_t Mode; } Init; } UART_HandleTypeDef;
#define USART2 ((void *)2)
#define UART_MODE_TX 1U
#define UART_MODE_RX 2U
static UART_HandleTypeDef huart2 = { USART2, {3U} };
static void __enable_irq(void) { fake_primask = 0U; }
static int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{ (void)uart; (void)data; (void)size; return HAL_OK; }
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{ (void)uart; (void)data; (void)size; return HAL_OK; }
AppState App_GetState(void) { return APP_STATE_DISARMED; }
uint32_t App_GetLastControlIntervalUs(void) { return 2000U; }
ControlMode Control_GetMode(void) { return CONTROL_MODE_MANUAL; }
int64_t Control_GetPositionTarget(MotorId id) { (void)id; return 0; }
int64_t Encoder_GetRelativeCount(MotorId id) { (void)id; return 0; }
float Encoder_GetSpeedCountsPerSecond(MotorId id) { (void)id; return 0.0f; }
const Mpu6050Sample *MPU6050_GetLatest(void) { return NULL; }
void DebugLog_Printf(const char *format, ...) { (void)format; }

#include "../2026_Capstone/Src/uno_uart.c"

static void send_frame(uint8_t active, uint8_t flags, uint8_t marker, uint32_t uptime, bool corrupt)
{
  uint8_t frame[UNO_CONTROL_FRAME_SIZE] = {0};
  uint16_t crc = 0xFFFFU;
  frame[0] = UNO_PROTOCOL_SOF_1; frame[1] = UNO_PROTOCOL_SOF_2;
  frame[2] = UNO_PROTOCOL_VERSION; frame[3] = UNO_PACKET_ARDUINO_CONTROL;
  UNO_WriteU16(&frame[4], UNO_CONTROL_PAYLOAD_SIZE);
  UNO_WriteU32(&frame[6], received_control_count+1U);
  UNO_WriteU32(&frame[10], uptime);
  frame[14] = active; frame[16] = flags; frame[17] = marker;
  for (unsigned i = 2U; i < sizeof(frame)-2U; ++i) crc = UNO_Crc16Update(crc, frame[i]);
  UNO_WriteU16(&frame[sizeof(frame)-2U], crc);
  if (corrupt) frame[sizeof(frame)-1U] ^= 1U;
  for (unsigned i = 0U; i < sizeof(frame); ++i) {
    rx_interrupt_byte = frame[i]; UNO_UART_OnRxComplete();
  }
}

static void start_auto_owner(void)
{
  reset_driver(); assert(UNO_UART_Init());
  assert(MotorDriver_BeginWebControl(fake_tick, 0U, false));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MAX_PULSE_MS));
}

static void start_off_owner(void)
{
  reset_driver(); assert(UNO_UART_Init());
  send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1000U, false);
  assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  uint32_t end = fake_tick+5000U;
  while (fake_tick < end) {
    fake_tick += 20U;
    send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1000U, false);
    assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  }
  assert(MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
}

int main(void)
{
  if (BODY_WEB_PD_MODE == 0) { puts("web parser output tests disabled"); return 0; }
  start_auto_owner();
  send_frame(0U, 0U, UNO_CONTROL_AUTONOMY_MARKER, 100U, false);
  assert(MotorDriver_IsWebOutputActive());
  UnoControlCommand cmd;
  assert(UNO_UART_GetControlCommand(&cmd));
  assert(cmd.autonomy_protocol && !cmd.active_override_valid && !cmd.active_enabled);
  send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 110U, true);
  assert(MotorDriver_IsWebOutputActive()); /* Bad CRC cannot execute an OFF. */
  send_frame(1U, 0U, UNO_CONTROL_AUTONOMY_MARKER, 120U, false);
  send_frame(0U, 2U, UNO_CONTROL_AUTONOMY_MARKER, 130U, false);
  assert(MotorDriver_IsWebOutputActive() && UNO_UART_GetReceivedControlCount() == 1U);
  send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 140U, false);
  assert_off(); assert(!MotorDriver_IsWebControlActive()); /* OFF without foreground task. */

  start_auto_owner();
  send_frame(0U, 0U, 0U, 100U, false);
  assert_off(); assert(!MotorDriver_IsWebControlActive()); /* Legacy default OFF fails closed. */
  assert(UNO_UART_GetControlCommand(&cmd) && cmd.active_override_valid && !cmd.autonomy_protocol);

  start_auto_owner();
  send_frame(1U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 1000U, false);
  assert(MotorDriver_IsWebOutputActive());
  send_frame(0U, 0U, UNO_CONTROL_AUTONOMY_MARKER, 100U, false); /* Gateway-only reboot. */
  assert_off(); assert(!MotorDriver_IsWebControlActive());
  if (MOTOR_OFF_CYCLE_MODE != 0) {
    for (unsigned stop = 0U; stop < 8U; ++stop) {
      start_off_owner();
      if (stop >= 4U) {
        off_cycle_command_ms = fake_tick-501U; MotorDriver_ResponseSafetyTick(fake_tick);
        assert_off(); assert(MotorDriver_IsOffCyclePaused());
        send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1005U, false);
        assert(MotorDriver_IsOffCyclePaused()); /* A single restored OFF never resumes PWM in RX IRQ. */
      }
      send_frame(1U, 1U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1010U, true);
      send_frame(0U, 2U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1010U, false);
      if (stop < 4U) { assert(MotorDriver_IsOffCycleOutputActive()); }
      else { assert_off(); assert(MotorDriver_IsOffCyclePaused()); }
      /* Bad CRC/flags cannot change a live OR paused owner. */
      if (stop%4U == 0U) { send_frame(1U, 1U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1010U, false); }
      if (stop%4U == 1U) { send_frame(0U, 0U, UNO_CONTROL_AUTONOMY_MARKER, fake_tick+1010U, false); }
      if (stop%4U == 2U) { send_frame(0U, 0U, 0U, fake_tick+1010U, false); }
      if (stop%4U == 3U) { send_frame(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 1U, false); }
      assert_off(); assert(!MotorDriver_IsOffCycleActive()); /* Revocation happens in RX IRQ, no task. */
      assert(!MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
    }
  }
  puts("UART autonomy metadata/CRC/explicit OFF/reboot tests passed (mock hardware only)");
  return 0;
}
