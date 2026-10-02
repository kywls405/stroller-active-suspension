/* Real motor/app/CLI/UART, fake timers/GPIO/clock. Never opens hardware. */
#define main legacy_driver_test_main
#include "test_motor_response.c"
#undef main

#include <stdarg.h>
#include <string.h>
#include "app_main.h"
#include "control.h"
#include "debug_log.h"
#include "encoder.h"
#include "mpu6050.h"
#include "uno_uart_protocol.h"
#define __USART_H__
#define USART2 ((void *)2)
#define UART_MODE_TX 1U
#define UART_MODE_RX 2U
#define RCC_CSR_IWDGRSTF (1UL << 29)
#define RCC_CSR_WWDGRSTF (1UL << 30)
typedef struct { void *Instance; struct { uint32_t Mode; } Init; } UART_HandleTypeDef;
static UART_HandleTypeDef huart2 = { USART2, {3U} }, huart3 = { (void *)3, {3U} };
static bool fake_rx_failure;
static char cycle_debug[131072];
static size_t cycle_debug_length;
static void __enable_irq(void) { fake_primask = 0U; }
static int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{ (void)uart; (void)data; (void)size; return fake_rx_failure ? 1 : HAL_OK; }
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{ (void)uart; (void)data; (void)size; return HAL_OK; }
void DebugLog_Init(void) { cycle_debug_length = 0U; cycle_debug[0] = '\0'; }
void DebugLog_Write(const char *message)
{
  size_t length = strlen(message);
  assert(cycle_debug_length+length < sizeof(cycle_debug));
  memcpy(cycle_debug+cycle_debug_length, message, length+1U); cycle_debug_length += length;
}
void DebugLog_Printf(const char *format, ...)
{
  char message[512]; va_list args; va_start(args, format);
  int length = vsnprintf(message, sizeof(message), format, args); va_end(args);
  assert(length >= 0 && (size_t)length < sizeof(message)); DebugLog_Write(message);
}
uint32_t DebugLog_GetFreeByteCount(void) { return 4096U; }
uint32_t DebugLog_GetDroppedByteCount(void) { return 0U; }
void Control_Init(void) { }
ControlMode Control_GetMode(void) { return CONTROL_MODE_MANUAL; }
int64_t Control_GetPositionTarget(MotorId id) { (void)id; return 0; }
int64_t Encoder_GetRelativeCount(MotorId id) { (void)id; return 0; }
float Encoder_GetSpeedCountsPerSecond(MotorId id) { (void)id; return 0.0f; }
const Mpu6050Sample *MPU6050_GetLatest(void) { return NULL; }
/* No MPU init/read, calibration, PD step or command-arm stubs: referencing
 * those from the active application would fail the native link. */
#include "../2026_Capstone/Src/uno_uart.c"
#define rx_interrupt_byte cli_rx_interrupt_byte
#include "../2026_Capstone/Src/debug_cli.c"
#undef rx_interrupt_byte
#include "../2026_Capstone/Src/app_main.c"

static void boot_cycle(uint32_t reset_status)
{
  reset_driver(); fake_rx_failure = false;
  App_SetResetStatus(reset_status); App_Init(); assert_off();
}
static void advance_cycle(uint32_t duration)
{
  uint32_t end = fake_tick+duration;
  while ((int32_t)(end-fake_tick) > 0) {
    uint32_t step = end-fake_tick; if (step > 10U) { step = 10U; }
    fake_tick += step; MotorDriver_ResponseSafetyTick(fake_tick);
    App_Task(); UNO_UART_OnTxComplete();
  }
}
static void cli_command(const char *command)
{
  for (const char *p = command; *p != '\0'; ++p) { cli_rx_interrupt_byte = (uint8_t)*p; DebugCLI_OnRxComplete(); }
  cli_rx_interrupt_byte = '\n'; DebugCLI_OnRxComplete(); App_Task();
}
static void send_control(uint8_t active, uint8_t flags, uint8_t marker, uint32_t uptime)
{
  uint8_t frame[UNO_CONTROL_FRAME_SIZE] = {0}; uint16_t crc = 0xFFFFU;
  frame[0] = UNO_PROTOCOL_SOF_1; frame[1] = UNO_PROTOCOL_SOF_2;
  frame[2] = UNO_PROTOCOL_VERSION; frame[3] = UNO_PACKET_ARDUINO_CONTROL;
  UNO_WriteU16(&frame[4], UNO_CONTROL_PAYLOAD_SIZE);
  UNO_WriteU32(&frame[6], received_control_count+1U); UNO_WriteU32(&frame[10], uptime);
  frame[14] = active; frame[16] = flags; frame[17] = marker;
  for (unsigned i = 2U; i < sizeof(frame)-2U; ++i) { crc = UNO_Crc16Update(crc, frame[i]); }
  UNO_WriteU16(&frame[sizeof(frame)-2U], crc);
  for (unsigned i = 0U; i < sizeof(frame); ++i) { rx_interrupt_byte = frame[i]; UNO_UART_OnRxComplete(); }
}

static void test_battery_boot_two_rounds_without_imu_or_commands(void)
{
  boot_cycle(0U);
  assert(g_motor_cycle.enabled && App_GetState() == APP_STATE_ARMED);
  assert(MotorDriver_GetStandaloneRestMs() == 5000U);
  for (unsigned step = 0U; step < 16U; ++step) {
    advance_cycle(MotorDriver_GetStandaloneRestMs()-1U); assert_off();
    assert(MotorDriver_GetStandaloneRestMs() == 1U);
    advance_cycle(1U);
    MotorId id = (MotorId)((step%8U)/2U); bool positive = step%2U == 0U;
    assert(fake_gpio.pins == (1U << (unsigned)id));
    assert(MotorDriver_GetState(id)->applied_command == (positive ? 0.4f : -0.4f));
    assert(g_motor_cycle.pulses == step+1U && g_motor_cycle.step == step%8U);
    assert(!MotorDriver_StartStandalonePulse(id, !positive)); /* Cannot extend or reverse live output. */
    advance_cycle(199U); assert(MotorDriver_IsStandaloneOutputActive());
    advance_cycle(1U); assert_off();
    assert(MotorDriver_GetStandaloneLastElapsedMs() == 200U);
    assert(MotorDriver_GetStandaloneRestMs() == 5000U);
  }
  assert(g_motor_cycle.cycles == 2U && g_motor_cycle.step == 0U);
  assert(UNO_UART_GetReceivedControlCount() == 0U); /* No command, no seat, no calibration. */
  assert(strstr(cycle_debug, "#MOTORCYCLE,output,stage=START,id=1,") != NULL);
  assert(strstr(cycle_debug, "r_ccr=400,l_ccr=0") != NULL);
  assert(strstr(cycle_debug, "#MOTORCYCLE,pulse_end,step=8,elapsed_ms=200,outputs_off=1,wait_ms=5000") != NULL);
  App_Disarm();
}

static void test_web_and_uart_do_not_select_or_revoke_motor_mode(void)
{
  boot_cycle(0U); advance_cycle(5000U);
  send_control(1U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 1000U);
  assert(MotorDriver_IsStandaloneOutputActive());
  send_control(0U, 1U, UNO_CONTROL_AUTONOMY_MARKER, 1010U);
  send_control(0U, 0U, UNO_CONTROL_AUTONOMY_MARKER, 1U); /* Gateway-only reboot also cannot control it. */
  send_control(0U, 0U, 0U, 2U);
  assert(MotorDriver_IsStandaloneOutputActive());
  cli_command("status"); cli_command("arm"); cli_command("mode imu"); cli_command("motor fl 0.5");
  cli_command("diag response arm"); cli_command("sd mount"); cli_command("fault clear");
  assert(MotorDriver_IsStandaloneOutputActive() && g_motor_cycle.pulses == 1U);
  advance_cycle(200U); assert_off();
  advance_cycle(5000U); assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  assert(g_motor_cycle.pulses == 2U); App_Disarm();

  reset_driver(); fake_rx_failure = true;
  App_SetResetStatus(0U); App_Init(); advance_cycle(5000U);
  assert(MotorDriver_IsStandaloneOutputActive()); /* Even failed optional UART RX is not an arming gate. */
  App_Disarm(); fake_rx_failure = false;
}

static void test_stop_fault_reset_and_preparation_guards(void)
{
  const char *stops[] = { "stop", "disarm", "estop", "motor stop", "diag stop", "diag offcycle stop" };
  for (unsigned i = 0U; i < sizeof(stops)/sizeof(stops[0]); ++i) {
    boot_cycle(0U); advance_cycle(5000U); advance_cycle(50U); cli_command(stops[i]);
    assert_off(); assert(g_motor_cycle.stopped && !g_motor_cycle.enabled);
    assert(!MotorDriver_IsStandaloneActive() && !MotorDriver_StandaloneHeartbeat());
    cli_command("arm"); cli_command("fault clear"); advance_cycle(10010U); assert_off();
    assert(!App_ClearFault() && !g_motor_cycle.enabled);
  }
  const FaultFlag faults[] = { FAULT_EMERGENCY_STOP, FAULT_MOTOR_INIT_FAILED, FAULT_INTERNAL_STATE, FAULT_DEBUG_RX_OVERFLOW };
  for (unsigned i = 0U; i < sizeof(faults)/sizeof(faults[0]); ++i) {
    boot_cycle(0U); advance_cycle(5000U); Fault_Set(faults[i]);
    MotorDriver_ResponseSafetyTick(fake_tick); assert_off();
    App_Task(); Fault_ClearAll(); advance_cycle(10010U); assert_off(); assert(!g_motor_cycle.enabled);
  }
  boot_cycle(0U); advance_cycle(5000U);
  fake_tick += 31U; MotorDriver_ResponseSafetyTick(fake_tick); assert_off();
  assert(MotorDriver_GetStandaloneStopReason() == MOTOR_FEEDBACK_STALE);
  App_Task(); advance_cycle(10010U); assert_off(); assert(!g_motor_cycle.enabled);
  for (unsigned reset = 0U; reset < 2U; ++reset) {
    boot_cycle(reset == 0U ? RCC_CSR_IWDGRSTF : RCC_CSR_WWDGRSTF);
    advance_cycle(10010U); assert_off(); assert(g_motor_cycle.stop_reason == CYCLE_STOP_WATCHDOG);
  }
  boot_cycle(0U); advance_cycle(5000U); assert(MotorDriver_IsStandaloneOutputActive()); App_Disarm();
  reset_driver(); fail_pwm = true; App_SetResetStatus(0U); App_Init();
  advance_cycle(10010U); assert_off(); assert(g_motor_cycle.stop_reason == CYCLE_STOP_INIT);
  for (unsigned race = 0U; race < 2U; ++race) {
    boot_cycle(0U); advance_cycle(4999U);
    if (race == 0U) { stop_in_delay = true; } else { fault_in_delay = FAULT_EMERGENCY_STOP; }
    advance_cycle(1U); assert_off(); assert(!g_motor_cycle.enabled);
  }
}

static void test_driver_locks_and_tick_wrap(void)
{
  boot_cycle(0U);
  assert(!MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  assert(!MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(!MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.4f, 200U));
  App_Disarm();
  for (unsigned method = 0U; method < 3U; ++method) {
    boot_cycle(0U); advance_cycle(5000U);
    if (method == 0U) { assert(!MotorDriver_EnableAll()); }
    if (method == 1U) { assert(!MotorDriver_SetDuty(MOTOR_FR, 0.4f)); }
    if (method == 2U) { MotorDriver_Disable(MOTOR_FR); }
    assert_off(); App_Task(); advance_cycle(10010U); assert_off();
  }
  reset_driver(); fake_tick = UINT32_MAX-5100U;
  App_SetResetStatus(0U); App_Init(); advance_cycle(5000U);
  advance_cycle(200U); assert_off(); assert(MotorDriver_GetStandaloneLastElapsedMs() == 200U);
  advance_cycle(4999U); assert_off(); advance_cycle(1U);
  assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f); App_Disarm();
}

int main(void)
{
  assert(MOTOR_STANDALONE_CYCLE_MODE == 1 && COMMISSIONING_MODE == 0 && BODY_WEB_PD_MODE == 0);
  test_battery_boot_two_rounds_without_imu_or_commands();
  test_web_and_uart_do_not_select_or_revoke_motor_mode();
  test_stop_fault_reset_and_preparation_guards();
  test_driver_locks_and_tick_wrap();
  puts("standalone battery-start four-motor/CLI/UART/IRQ tests passed (mock hardware only)");
  return 0;
}
