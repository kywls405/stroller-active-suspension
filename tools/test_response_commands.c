/* Host-only command/state-machine regression using the real commissioning.c.
 * Reuses fake driver hardware; no serial port, board, or network access.
 */
#define main driver_test_main
#include "test_motor_response.c"
#undef main

#include <stdarg.h>
#include <string.h>
#include "commissioning.h"
#include "imu_shadow.h"
#include "debug_log.h"
#include "app_main.h"
#include "control.h"
static ControlMode fake_control_mode;
bool Control_SetMode(ControlMode mode)
{ fake_control_mode = mode; MotorDriver_DisableAll(); return true; }
#define TIM_CR1_CEN 1U
#define TIM_SMCR_SMS 7U
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E 16U
volatile ImuShadowSnapshot g_imu_shadow;
static Mpu6050Sample fake_body;
static UnoControlCommand fake_seat;
static uint32_t fake_command_reads, fake_expire_at_read;
static char fake_debug[32768];
static size_t fake_debug_length;

void DebugLog_Write(const char *message)
{
  size_t length = strlen(message);
  assert(fake_debug_length + length < sizeof(fake_debug));
  memcpy(fake_debug + fake_debug_length, message, length + 1U);
  fake_debug_length += length;
}
void DebugLog_Printf(const char *format, ...)
{
  char message[512]; /* Match the production formatter; detect truncation. */
  va_list args;
  va_start(args, format);
  int length = vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  assert(length >= 0 && (size_t)length < sizeof(message));
  DebugLog_Write(message);
}
uint32_t DebugLog_GetFreeByteCount(void) { return 4096U; }
uint32_t DebugLog_GetDroppedByteCount(void) { return 0U; }
uint32_t UNO_UART_GetDropCount(void) { return 0U; }
uint32_t UNO_UART_GetReceivedControlCount(void) { return 42U; }
uint32_t UNO_UART_GetRxCrcErrorCount(void) { return 0U; }
bool UNO_UART_GetControlCommand(UnoControlCommand *command)
{
  if (++fake_command_reads == fake_expire_at_read) { fake_tick += 501U; }
  *command = fake_seat;
  return command->valid;
}
const Mpu6050Sample *MPU6050_GetLatest(void) { return &fake_body; }
uint32_t App_GetLastControlIntervalUs(void) { return 2000U; }
uint32_t App_GetControlOverrunCount(void) { return 0U; }
int64_t Encoder_GetRelativeCount(MotorId id) { (void)id; return 0; }
int32_t Encoder_GetDelta(MotorId id) { (void)id; return 0; }
float Encoder_GetSpeedCountsPerSecond(MotorId id) { (void)id; return 0.0f; }
bool Encoder_ReadHardwareSnapshot(MotorId id, EncoderHardwareSnapshot *snapshot)
{
  (void)id;
  memset(snapshot, 0, sizeof(*snapshot));
  return true;
}
bool Encoder_ProbeInputs(MotorId id, EncoderInputProbe *probe)
{
  (void)id;
  memset(probe, 0, sizeof(*probe));
  return true;
}
void ImuShadow_Init(void) { memset((void *)&g_imu_shadow, 0, sizeof(g_imu_shadow)); }
void ImuShadow_CancelCalibration(void) { }
bool ImuShadow_BeginCalibration(uint32_t now_ms) { (void)now_ms; return false; }
bool ImuShadow_BeginBodyCalibration(uint32_t now_ms) {
  if ((g_imu_shadow.flags & SHADOW_CHASSIS_FRESH) == 0U) { return false; }
  g_imu_shadow.state = IMU_SHADOW_CALIBRATING;
  g_imu_shadow.calibration_start_ms = now_ms;
  return true;
}

#include "../2026_Capstone/Src/commissioning.c"

static void fresh_inputs(uint32_t tick)
{
  fake_tick = tick;
  fake_body.valid = true;
  fake_body.timestamp_ms = tick;
  fake_seat.valid = fake_seat.seat_imu_valid = true;
  fake_seat.received_tick_ms = tick;
  g_imu_shadow.time_ms = tick;
  g_imu_shadow.flags = SHADOW_CHASSIS_FRESH | SHADOW_SEAT_FRESH | SHADOW_CALIBRATED;
  g_imu_shadow.pose_time_ms[0] = tick;
}
static void reset_commands(void)
{
  reset_driver();
  fake_debug_length = 0U; fake_debug[0] = '\0';
  memset(&fake_body, 0, sizeof(fake_body));
  memset(&fake_seat, 0, sizeof(fake_seat));
  fake_command_reads = fake_expire_at_read = 0U;
  ImuShadow_Init();
  Commissioning_Init();
  /* Original TTL/ON regressions run with the new bench mode inhibited by a
   * real stop. Dedicated tests below exercise its normal OFF-only entry. */
  Commissioning_Stop();
  g_imu_shadow.state = IMU_SHADOW_READY;
  g_imu_shadow.calibration_id = 1U;
  g_imu_shadow.calibrated_mask = 3U;
  fake_seat.autonomy_protocol = fake_seat.active_override_valid = true;
  g_imu_shadow.rest_accel_mps2[0][2] = -9.80665f;
  fresh_inputs(100U);
  Commissioning_Task(true, true);
  assert_off();
}
static void command(const char *motor, const char *duty, const char *ms)
{
  assert(Commissioning_HandleCommand("response", motor, duty, ms));
}
static void arm_and_request(void)
{
  command("arm", NULL, NULL);
  assert(response_permit);
  assert_off();
  command("fl", "10", "50");
  assert(!response_permit);
  assert(g_commissioning.phase == DIAG_RESPONSE_WAIT);
  assert_off();
}

static void test_one_use_permission(void)
{
  reset_commands();
  command("fl", "10", "50");
  assert(g_commissioning.run_id == 0U);
  command("arm", NULL, NULL);
  command("flfr", "10", "50");
  assert(!response_permit && g_commissioning.run_id == 0U);
  command("fr", "10", "50");
  assert(g_commissioning.run_id == 0U);
  command("arm", NULL, NULL);
  fresh_inputs(5100U);
  command("fl", "10", "50");
  assert(g_commissioning.run_id == 0U);
  assert_off();
  reset_commands();
  g_imu_shadow.state = IMU_SHADOW_UNCALIBRATED;
  command("arm", NULL, NULL);
  assert(!response_permit);
  assert_off();
}

static void test_complete_without_repeating(void)
{
  reset_commands();
  Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED);
  arm_and_request();
  assert(Fault_HasCritical() && !Commissioning_HasBlockingFaults());
  fresh_inputs(300U);
  Commissioning_Task(true, true);
  assert_off();
  fake_debug_length = 0U; fake_debug[0] = '\0';
  fresh_inputs(350U);
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_RESPONSE_DRIVE);
  assert(MotorDriver_IsEnabled(MOTOR_FL));
  assert(strstr(fake_debug, "R,1,1,") != NULL); /* run BEFORE record index. */
  command("fr", "10", "50");
  assert(!MotorDriver_IsEnabled(MOTOR_FR));
  fresh_inputs(400U);
  Commissioning_SafetyTick(fake_tick); /* Outputs stop even without foreground. */
  assert(g_commissioning.deadline_fired);
  assert_off();
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_RESPONSE_SETTLE);
  fresh_inputs(1150U);
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_COMPLETE);
  fresh_inputs(3000U);
  Commissioning_Task(true, true);
  command("fr", "10", "50");
  assert(g_commissioning.run_id == 1U);
  assert_off();
}

static void test_response_duty_cap(void)
{
  reset_commands();
  command("arm", NULL, NULL);
  command("fl", "40", "20");
  assert(g_commissioning.phase == DIAG_RESPONSE_WAIT);
  assert(g_commissioning.requested_duty == MOTOR_RESPONSE_MAX_DUTY);
  assert_off();
  Commissioning_Stop();
  assert_off();

  reset_commands();
  command("arm", NULL, NULL);
  command("flrr", "-40", "20");
  assert(g_commissioning.phase == DIAG_RESPONSE_WAIT);
  fresh_inputs(350U);
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_RESPONSE_DRIVE);
  assert(MotorDriver_IsEnabled(MOTOR_FL));
  assert(MotorDriver_IsEnabled(MOTOR_RR));
  assert(!MotorDriver_IsEnabled(MOTOR_FR));
  assert(!MotorDriver_IsEnabled(MOTOR_RL));
  Commissioning_Stop();
  assert_off();

  reset_commands();
  command("arm", NULL, NULL);
  command("fl", "40.1", "20");
  assert(g_commissioning.run_id == 0U);
  assert_off();

  reset_commands();
  assert(MotorDriver_SetDutyLimit(0.30f));
  command("arm", NULL, NULL);
  command("fl", "40", "20");
  assert(g_commissioning.run_id == 0U); /* Reject before starting a run. */
  assert_off();
}

static void test_arm_checks_and_drive_stop_scope(void)
{
  for (unsigned failure = 0U; failure < 5U; ++failure)
  {
    reset_commands();
    if (failure == 0U) { fake_body.valid = false; }
    if (failure == 1U) { fake_seat.seat_imu_valid = false; }
    if (failure == 2U) { fake_seat.active_enabled = true; }
    if (failure == 3U) { g_imu_shadow.state = IMU_SHADOW_UNCALIBRATED; }
    if (failure == 4U) { g_imu_shadow.flags |= SHADOW_NONFINITE; }
    command("arm", NULL, NULL);
    assert(!response_permit);
    assert_off();
  }

  /* Once the bounded pulse begins, IMU freshness/pose/calibration changes are
   * logged but do not cut it short. The hard duration/fault stop still applies. */
  reset_commands();
  arm_and_request();
  fresh_inputs(350U);
  Commissioning_Task(true, true);
  assert(MotorDriver_IsResponsePulseActive());
  fake_body.valid = false;
  fake_seat.valid = false;
  fake_seat.active_enabled = true;
  g_imu_shadow.state = IMU_SHADOW_UNCALIBRATED;
  g_imu_shadow.flags |= SHADOW_NONFINITE;
  fake_tick = 352U;
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_RESPONSE_DRIVE);
  assert(MotorDriver_IsResponsePulseActive());
  Fault_Set(FAULT_POSITION_LIMIT);
  Commissioning_SafetyTick(fake_tick);
  assert_off();
  Commissioning_Task(true, true);
  assert(g_commissioning.phase == DIAG_ABORTED);
  assert_off();

  reset_commands();
  arm_and_request();
  Commissioning_Stop();
  assert(g_commissioning.phase == DIAG_ABORTED);
  assert_off();
}

static void feedback_command(const char *action, const char *first, const char *second)
{ assert(Commissioning_HandleCommand("feedback", action, first, second)); }

static void run_feedback_to(uint32_t end)
{
  while (fake_tick < end)
  {
    fresh_inputs(fake_tick + 10U);
    Commissioning_SafetyTick(fake_tick);
    Commissioning_Task(true, true);
  }
}

static void test_body_feedback_commands_and_pd(void)
{
  reset_commands();
  feedback_command("target", "0.5", "0");
  assert(g_body_feedback.offset_deg[0] == 0.5f);
  feedback_command("pd", "1000", NULL); /* Not armed. */
  assert(g_commissioning.run_id == 0U);
  feedback_command("arm", NULL, NULL);
  feedback_command("pd", "1001", NULL);
  assert(!feedback_permit && g_commissioning.run_id == 0U);
  feedback_command("arm", NULL, NULL);
  feedback_command("pd", "1000", NULL); /* Both P+D available immediately. */
  assert(g_body_feedback.mode == BODY_PD_PD);
  assert(g_commissioning.phase == DIAG_FEEDBACK_PRE);
  run_feedback_to(360U);
  assert(MotorDriver_IsFeedbackWindowActive() && MotorDriver_IsResponsePulseActive());
  assert(MotorDriver_IsEnabled(MOTOR_FR) && MotorDriver_IsEnabled(MOTOR_RL));
  assert(!MotorDriver_IsEnabled(MOTOR_FL) && !MotorDriver_IsEnabled(MOTOR_RR));
  assert(g_body_feedback.demand_dps[0] == 2.0f);
  fake_seat.seat_imu_valid = false;
  g_imu_shadow.flags = SHADOW_CHASSIS_FRESH | SHADOW_CALIBRATED;
  Commissioning_Task(true, true); /* Seat validity is not a body feedback prerequisite. */
  assert(g_commissioning.phase == DIAG_FEEDBACK_RUN);
  run_feedback_to(1360U);
  assert(g_commissioning.phase == DIAG_FEEDBACK_POST);
  assert_off();
  run_feedback_to(2120U);
  assert(g_commissioning.phase == DIAG_COMPLETE);
  assert(MotorDriver_GetFeedbackPulseCount() <= 2U);
  assert(MotorDriver_GetFeedbackOnBudgetMs() <= 200U);
  assert(strstr(fake_debug, "#FEEDBACK,complete,") != NULL);
  assert(strstr(fake_debug, "B,1,") != NULL);
  assert(strstr(fake_debug, "R,1,") != NULL); /* Body/seat pose still logged in feedback. */
  feedback_command("pd", "1000", NULL);
  assert(g_commissioning.run_id == 1U); /* Completion cannot automatically repeat. */
  assert_off();

  /* Feedback must react while PWM is held, not just choose an open-loop pair
   * at the start. Entering the target deadband ends the current pulse early. */
  reset_commands();
  feedback_command("target", "0.5", "0");
  feedback_command("arm", NULL, NULL);
  feedback_command("pd", "1000", NULL);
  run_feedback_to(360U);
  assert(MotorDriver_IsResponsePulseActive());
  g_imu_shadow.roll_rad[0] = 0.5f / 57.2957795f;
  fresh_inputs(fake_tick + 10U);
  Commissioning_Task(true, true);
  assert(g_body_feedback.requested_mask == 0U);
  assert(MotorDriver_IsFeedbackWindowActive());
  assert(!MotorDriver_IsResponsePulseActive());
  assert_off();
  Commissioning_Stop();

  reset_commands();
  feedback_command("target", "1.1", "0");
  assert(g_body_feedback.offset_deg[0] == 0.0f);
  feedback_command("gains", "nan", "0.2");
  assert(g_body_feedback.kp == BODY_PD_DEFAULT_KP);
  feedback_command("target", "0.5", "0");
  feedback_command("arm", NULL, NULL);
  feedback_command("once", NULL, NULL);
  run_feedback_to(360U);
  g_imu_shadow.roll_rad[0] = 0.15f / 57.2957795f;
  run_feedback_to(1220U);
  assert(g_commissioning.phase == DIAG_COMPLETE);
  assert(g_body_feedback.direction_checked == 1U);
  assert(MotorDriver_GetFeedbackPulseCount() == 1U);
  assert_off();

  for (unsigned failure = 0U; failure < 5U; ++failure)
  {
    reset_commands();
    feedback_command("target", "0.5", "0");
    feedback_command("arm", NULL, NULL);
    feedback_command("pd", NULL, NULL);
    run_feedback_to(360U);
    if (failure == 0U) { fake_body.valid = false; }
    if (failure == 1U) { g_imu_shadow.roll_rad[0] = 4.0f / 57.2957795f; }
    if (failure == 2U) { fake_seat.active_enabled = true; }
    if (failure == 3U) { ++g_imu_shadow.calibration_id; }
    if (failure == 4U) { Commissioning_Stop(); }
    if (failure == 3U) {
      feedback_command("status", NULL, NULL);
      assert(g_body_feedback.calibration_id != g_imu_shadow.calibration_id);
    }
    Commissioning_Task(true, true);
    assert(g_commissioning.phase == DIAG_ABORTED);
    assert_off();
    assert(!MotorDriver_IsFeedbackWindowActive());
  }
}

static void web_command(const char *action, const char *first, const char *second)
{ assert(Commissioning_HandleCommand("web", action, first, second)); }

static void advance_web(uint32_t duration)
{
  uint32_t end = fake_tick+duration;
  while ((int32_t)(end-fake_tick) > 0) {
    uint32_t step = end-fake_tick;
    if (step > 10U) { step = 10U; }
    fresh_inputs(fake_tick+step);
    Commissioning_SafetyTick(fake_tick);
    Commissioning_Task(true, true);
  }
}

static void start_web(void)
{
  reset_commands(); /* Fresh OFF has been observed. */
  g_imu_shadow.roll_rad[0] = -2.5f/57.2957795f;
  fake_seat.active_enabled = true;
  last_trace_ms = 0U;
  fresh_inputs(110U); Commissioning_Task(true, true);
  assert(Commissioning_IsWebActive() && MotorDriver_IsWebControlActive());
  assert(fake_control_mode == CONTROL_MODE_IMU_DAMPING);
  assert_off(); /* ON is not an immediate 40% kick. */
  advance_web(BODY_WEB_START_HOLD_MS);
  assert(MotorDriver_IsWebOutputActive() && MotorDriver_GetWebPulseCount() == 1U);
}

static void test_web_control(void)
{
  reset_commands();
  if (BODY_WEB_PD_MODE == 0) {
    fake_seat.active_enabled = true; Commissioning_Task(true, true);
    assert(!Commissioning_IsWebActive()); assert_off(); return;
  }
  Commissioning_Init();
  fake_seat.active_enabled = true;
  Commissioning_Task(true, true);
  assert(!Commissioning_IsWebActive()); assert_off(); /* Boot-held ON is never authority. */

  reset_commands();
  web_command("status", NULL, NULL);
  assert(strstr(fake_debug, "firmware=" APP_CONTROL_RELEASE ",") != NULL);
  assert(strstr(fake_debug, "web_pulse_diag=1,") != NULL);
  assert(strstr(fake_debug, "timeout_recovery=1,") != NULL);
  assert(strstr(fake_debug, "#WEBPD,diagnostics,version=1,records_lost=0,ttl_bytes_lost=0,") != NULL);
  assert(strstr(fake_debug, "status,version=8,revision=4,") != NULL);
  assert(strstr(fake_debug, "config,version=8,revision=4,start_mdeg=400,start_hold_ms=250,stop_mdeg=150,") != NULL);
  assert(strstr(fake_debug, "min_pulse_ms=150,max_pulse_ms=180,timeout_recovery=1") != NULL);
  assert(strstr(fake_debug, "error_growth_basis=ANGLE_ONLY,error_growth_hold_ms=250,direction_deadband_milli=5") != NULL);
  assert(strstr(fake_debug, "rest_ms=1500,window_ms=10000,max_starts=2,max_on_ms=360") != NULL);
  g_imu_shadow.pitch_rad[0] = 0.41f/57.2957795f;
  fake_seat.active_enabled = true;
  fresh_inputs(110U); Commissioning_Task(true, true);
  assert(Commissioning_IsWebActive()); assert_off();
  advance_web(BODY_WEB_START_HOLD_MS-10U);
  assert_off(); assert(MotorDriver_GetWebPulseCount() == 0U);
  advance_web(10U);
  assert(MotorDriver_IsWebOutputActive() && MotorDriver_GetWebPulseCount() == 1U);
  assert(MotorDriver_IsEnabled(MOTOR_FL) && MotorDriver_IsEnabled(MOTOR_RR));
  assert(g_body_web.requested_pulse_ms == BODY_WEB_MIN_PULSE_MS);
  assert(strstr(fake_debug, "#WEBPD,output,diag=1,") == NULL); /* No formatting while ON. */
  g_imu_shadow.pitch_rad[0] = 0.0f;
  advance_web(10U); assert_off();
  assert(strstr(fake_debug, "#WEBPD,output,diag=1,stage=START,id=1,") != NULL);
  assert(strstr(fake_debug, "#WEBPD,pwm,diag=1,stage=START,id=1,motor=0,r_ccr=0,l_ccr=400,r_arr=999,l_arr=999") != NULL);
  advance_web(10U); /* Deferred END follows START, no new motor output. */
  assert_off();
  assert(strstr(fake_debug, "requested_ms=150,elapsed_ms=10,mask=9,duty_permille=-400,reason=ZERO_DEMAND,en_latch=0,en_input=0,") != NULL);
  Commissioning_Stop();

  reset_commands(); /* A maintained small tilt gets 150 ms, never a renewed deadline. */
  g_imu_shadow.pitch_rad[0] = 1.2f/57.2957795f;
  fake_seat.active_enabled = true;
  advance_web(10U+BODY_WEB_START_HOLD_MS);
  assert(MotorDriver_IsWebOutputActive() && g_body_web.requested_pulse_ms == BODY_WEB_MIN_PULSE_MS);
  advance_web(BODY_WEB_MIN_PULSE_MS-1U); assert(MotorDriver_IsWebOutputActive());
  advance_web(1U); assert_off();
  assert(MotorDriver_GetWebPulseCount() == 1U && MotorDriver_GetWebWindowOnMs() == BODY_WEB_MIN_PULSE_MS);
  advance_web(10U);
  assert(strstr(fake_debug, "requested_ms=150,elapsed_ms=150,mask=9,duty_permille=-400,reason=DEADLINE,") != NULL);
  Commissioning_Stop();

  start_web();
  assert(MotorDriver_IsEnabled(MOTOR_FR) && MotorDriver_IsEnabled(MOTOR_RL));
  assert(strstr(fake_debug, "A,1,") != NULL);
  assert(strstr(fake_debug, "control=PULSE_GUARDED") != NULL);
  fake_seat.seat_imu_valid = false;
  fresh_inputs(fake_tick+10U); fake_seat.seat_imu_valid = false;
  g_imu_shadow.flags = SHADOW_CHASSIS_FRESH | SHADOW_CALIBRATED;
  Commissioning_Task(true, true); assert(Commissioning_IsWebActive());
  web_command("gains", "7", "0.3"); assert(g_body_web.kp == BODY_WEB_DEFAULT_KP);
  g_imu_shadow.roll_rad[0] = 0.0f;
  fresh_inputs(fake_tick+10U); Commissioning_Task(true, true);
  assert_off(); assert(Commissioning_IsWebActive());
  web_command("stop", NULL, NULL); assert_off();
  advance_web(10U);
  assert(!Commissioning_IsWebActive()); /* Held ON cannot rearm after stop. */
  fake_seat.active_enabled = false;
  advance_web(10U);
  web_command("gains", "7", "0.3"); assert(g_body_web.kp == 7.0f);
  web_command("gains", "nan", "0.2"); assert(g_body_web.kp == 7.0f);
  fake_seat.active_enabled = true;
  advance_web(10U); assert(Commissioning_IsWebActive()); assert_off();
  fake_seat.active_enabled = false;
  advance_web(10U); assert_off(); assert(!Commissioning_IsWebActive());
  assert(fake_control_mode == CONTROL_MODE_MANUAL);

  for (unsigned failure = 0U; failure < 5U; ++failure) {
    start_web();
    if (failure == 0U) { fake_tick += 501U; }
    if (failure == 1U) { fake_body.valid = false; }
    if (failure == 2U) { ++g_imu_shadow.calibration_id; }
    if (failure == 3U) { g_imu_shadow.roll_rad[0] = 9.0f/57.2957795f; fresh_inputs(fake_tick+10U); }
    if (failure == 4U) { MotorDriver_DisableAll(); }
    Commissioning_Task(true, true); assert_off();
    assert(!Commissioning_IsWebActive());
    advance_web(10U); assert_off();
  }
  reset_commands();
  feedback_command("target", "1", "1");
  fake_seat.active_enabled = true;
  advance_web(10U);
  assert(Commissioning_IsWebActive() && g_body_web.requested_mask == 0U);
  assert_off(); /* No TTL target offset inherited. */
  trace_enabled = false;
  for (unsigned n = 0U; n < 2000U; ++n) {
    g_imu_shadow.roll_rad[0] = (n%2U ? 0.39f : -0.39f)/57.2957795f;
    advance_web(10U);
  }
  assert(Commissioning_IsWebActive() && MotorDriver_GetWebPulseCount() == 0U);
  assert_off(); /* No accumulated starts from indefinitely small motion. */
}

static void test_web_command_timeout_recovery(void)
{
#if BODY_WEB_PD_MODE != 0
  reset_commands();
  fake_seat.active_enabled = true;
  advance_web(10U);
  assert(Commissioning_IsWebActive()); assert_off();
  uint32_t rx_ms = fake_seat.received_tick_ms;
  uint32_t cal_id = g_imu_shadow.calibration_id;
  fresh_inputs(fake_tick+501U); fake_seat.received_tick_ms = rx_ms;
  Commissioning_Task(true, true);
  assert_off(); assert(!Commissioning_IsWebActive());
  assert(Fault_GetFlags() == FAULT_COMMAND_TIMEOUT);
  assert(strstr(fake_debug, "command_timeout,stage=ENTRY,cause=STALE_FRAME,") != NULL);
  assert(strstr(fake_debug, "age_ms=501,limit_ms=500,") != NULL);
  assert(strstr(fake_debug, "rx_count=42,crc_errors=0,outputs_off=1") != NULL);

  advance_web(10U); /* A restored but held ON is not recovery authority. */
  assert_off(); assert(!Commissioning_IsWebActive());
  assert(Fault_GetFlags() == FAULT_COMMAND_TIMEOUT && !web_allow_start);
  fake_seat.active_enabled = false;
  for (unsigned invalid_off = 0U; invalid_off < 3U; ++invalid_off) {
    fresh_inputs(fake_tick+10U); fake_seat.active_override_valid = true;
    if (invalid_off == 0U) { fake_seat.valid = false; }
    if (invalid_off == 1U) { fake_seat.received_tick_ms = fake_tick-501U; }
    if (invalid_off == 2U) { fake_seat.active_override_valid = false; }
    Commissioning_Task(true, true);
    assert_off(); assert(!web_allow_start && !Commissioning_IsWebActive());
    assert(Fault_GetFlags() == FAULT_COMMAND_TIMEOUT);
  }
  Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED);
  fake_seat.active_override_valid = true;
  advance_web(10U);
  assert_off(); assert(!Commissioning_IsWebActive() && web_allow_start);
  assert(Fault_GetFlags() == FAULT_ENCODER_DELTA_EXCEEDED);
  assert(fake_primask == 0U && g_imu_shadow.calibration_id == cal_id);
  assert(strstr(fake_debug, "remaining_faults=0x00000800,outputs_off=1,requires_fresh_ON=1") != NULL);
  advance_web(10U);
  const char *recovered = strstr(fake_debug, "#WEBPD,timeout_recovered,");
  assert(recovered != NULL && strstr(recovered+1, "#WEBPD,timeout_recovered,") == NULL);
  fake_seat.active_enabled = true;
  advance_web(10U);
  assert(Commissioning_IsWebActive() && MotorDriver_IsWebControlActive());
  assert_off(); assert(MotorDriver_GetWebPulseCount() == 0U);

  const FaultFlag other_faults[] = {FAULT_EMERGENCY_STOP, FAULT_IMU_IO_ERROR};
  for (unsigned i = 0U; i < sizeof(other_faults)/sizeof(other_faults[0]); ++i) {
    reset_commands();
    Fault_Set(FAULT_COMMAND_TIMEOUT); Fault_Set(other_faults[i]);
    g_body_web.blocked = 1U; web_allow_start = false;
    advance_web(10U);
    assert(Fault_GetFlags() == (uint32_t)other_faults[i]);
    assert_off(); assert(Commissioning_HasBlockingFaults());
    fake_seat.active_enabled = true; advance_web(10U);
    assert_off(); assert(!Commissioning_IsWebActive());
    assert(Fault_GetFlags() == (uint32_t)other_faults[i]);
  }

  /* Recovery may not clear a fault while EN/PWM are still live, nor refund
   * a reservation/rest period after those outputs have been disabled. */
  start_web();
  UnoControlCommand off = fake_seat; off.active_enabled = false;
  uint32_t starts = MotorDriver_GetWebWindowStarts();
  uint32_t on_ms = MotorDriver_GetWebWindowOnMs();
  cal_id = g_imu_shadow.calibration_id;
  Fault_Set(FAULT_COMMAND_TIMEOUT);
  assert(!Diag_WebAcceptOff(&off));
  assert(Fault_GetFlags() == FAULT_COMMAND_TIMEOUT && MotorDriver_IsWebOutputActive());
  MotorDriver_DisableAll(); assert_off();
  fake_primask = 1U;
  assert(Diag_WebAcceptOff(&off));
  assert(fake_primask == 1U); fake_primask = 0U;
  assert(Fault_GetFlags() == FAULT_NONE && !MotorDriver_IsWebControlActive());
  assert(MotorDriver_GetWebWindowStarts() == starts && MotorDriver_GetWebWindowOnMs() == on_ms);
  assert(MotorDriver_GetWebRestRemainingMs() == BODY_WEB_COAST_MS);
  assert(g_imu_shadow.calibration_id == cal_id);

  reset_commands();
  Fault_Set(FAULT_COMMAND_TIMEOUT);
  fresh_inputs(4U); fake_seat.received_tick_ms = UINT32_MAX-5U;
  assert(Diag_WebAcceptOff(&fake_seat)); /* Fresh OFF across tick wrap. */
  assert(Fault_GetFlags() == FAULT_NONE); assert_off();

  for (unsigned failure = 0U; failure < 3U; ++failure) {
    reset_commands(); fake_seat.active_enabled = true; advance_web(10U);
    assert(Commissioning_IsWebActive()); assert_off();
    fresh_inputs(fake_tick+10U);
    if (failure == 0U) { fake_seat.active_override_valid = false; }
    if (failure == 1U) { fake_seat.valid = false; }
    if (failure == 2U) { fake_expire_at_read = fake_command_reads+2U; }
    Commissioning_Task(true, true);
    assert_off(); assert(!Commissioning_IsWebActive());
    assert(Fault_GetFlags() == FAULT_COMMAND_TIMEOUT);
    assert(strstr(fake_debug, failure == 0U ? "stage=ENTRY,cause=OVERRIDE_LOST," :
        failure == 1U ? "stage=ENTRY,cause=INVALID_COMMAND," :
        "stage=OWNER_RECHECK,cause=STALE_FRAME,") != NULL);
  }
#endif
}

static void test_web_response_and_frequency_guards(void)
{
  if (BODY_WEB_PD_MODE == 0) { return; }
  start_web(); trace_enabled = false;
  /* Actual enable preparation and 10 ms mock sampling also consume time. */
  advance_web(2U*(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS)+100U);
  assert_off(); assert(!Commissioning_IsWebActive());
  assert(g_body_web.stop_reason == BODY_WEB_STOP_NO_RESPONSE);
  assert(g_body_web.blocked && Commissioning_HasBlockingFaults());
  assert(MotorDriver_GetWebPulseCount() == 2U);
  assert(!(Fault_GetTelemetryFlags() & FAULT_INVALID_CONTROL_OUTPUT));
  assert(strstr(fake_debug, "BODY_ERROR_NOT_REDUCING") != NULL);
  advance_web(100U); assert_off(); assert(!Commissioning_IsWebActive());

  start_web(); trace_enabled = false;
  g_imu_shadow.roll_rad[0] = -3.2f/57.2957795f;
  advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS);
  assert_off(); assert(Commissioning_IsWebActive());
  assert(g_body_web.error_growth_pending && g_body_web.error_growth_elapsed_ms == 0U);
  advance_web(BODY_WEB_ERROR_GROWTH_HOLD_MS-1U);
  assert_off(); assert(Commissioning_IsWebActive());
  assert(MotorDriver_GetWebPulseCount() == 1U); /* No dose during confirmation. */
  advance_web(1U);
  assert_off(); assert(g_body_web.stop_reason == BODY_WEB_STOP_ERROR_GROWING);
  assert(strstr(fake_debug, "#WEBPD,response_stop,run=1,reason_name=BODY_ERROR_GROWING,basis=ANGLE_ONLY_PERSISTENT,") != NULL);
  assert(strstr(fake_debug, "observed_hold_ms=250,episode_pulses=1,outputs_off=1") != NULL);

  start_web(); trace_enabled = false;
  advance_web(BODY_WEB_MAX_PULSE_MS);
  g_imu_shadow.roll_rad[0] = -1.8f/57.2957795f;
  advance_web(BODY_WEB_COAST_MS);
  assert(MotorDriver_GetWebPulseCount() == 2U);
  advance_web(BODY_WEB_MAX_PULSE_MS);
  g_imu_shadow.roll_rad[0] = -0.25f/57.2957795f;
  /* A steady P/D cancellation preserves the episode without a third dose.
   * This mock is only to test the episode across a rolling-window expiry. */
  g_imu_shadow.angular_rate_rads[0][0] = 2.0f/57.2957795f;
  web_context.filtered_rate_dps[0] = 2.0f;
  advance_web(BODY_WEB_COAST_MS+BODY_WEB_BUDGET_WINDOW_MS);
  assert_off(); assert(MotorDriver_GetWebPulseCount() == 2U);
  assert(Commissioning_IsWebActive());
  g_imu_shadow.angular_rate_rads[0][0] = 0.0f;
  web_context.filtered_rate_dps[0] = 0.0f;
  advance_web(10U);
  assert(MotorDriver_GetWebPulseCount() == 3U);
  advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS);
  assert_off(); assert(g_body_web.stop_reason == BODY_WEB_STOP_EPISODE);

  /* Quiet periods reset only the feedback episode, NOT the rolling exposure. */
  start_web(); trace_enabled = false;
  for (unsigned pulse = 1U; pulse <= BODY_WEB_MAX_STARTS_IN_WINDOW; ++pulse) {
    assert(MotorDriver_GetWebPulseCount() == pulse);
    g_imu_shadow.roll_rad[0] = 0.0f;
    advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS+BODY_WEB_QUIET_RESET_MS);
    assert_off(); assert(Commissioning_IsWebActive());
    g_imu_shadow.roll_rad[0] = -2.5f/57.2957795f;
    advance_web(BODY_WEB_START_HOLD_MS+20U);
  }
  assert_off(); assert(g_body_web.stop_reason == BODY_WEB_STOP_DRIVE_BUDGET);
  assert(!Commissioning_IsWebActive());
  assert(MotorDriver_GetWebWindowStarts() == 2U);
  fake_seat.active_enabled = false; advance_web(10U);
  fake_seat.active_enabled = true; advance_web(BODY_WEB_START_HOLD_MS+20U);
  assert_off(); assert(!Commissioning_IsWebActive()); /* OFF/ON cannot erase budget. */

  reset_commands(); Commissioning_Init();
  fake_seat.active_enabled = false;
  fake_seat.received_tick_ms = fake_tick-501U;
  Commissioning_Task(true, true);
  fake_seat.active_enabled = true; advance_web(10U);
  assert_off(); assert(!Commissioning_IsWebActive()); /* Stale OFF never grants an arm. */
}

static void test_web_angle_growth_confirmation_and_interruptions(void)
{
  if (BODY_WEB_PD_MODE == 0) { return; }
  start_web(); trace_enabled = false;
  g_imu_shadow.roll_rad[0] = -3.2f/57.2957795f;
  advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS+240U);
  assert(Commissioning_IsWebActive() && g_body_web.error_growth_pending);
  assert_off(); assert(MotorDriver_GetWebPulseCount() == 1U);
  g_imu_shadow.roll_rad[0] = -2.5f/57.2957795f;
  advance_web(10U);
  assert(Commissioning_IsWebActive() && !g_body_web.error_growth_pending);
  assert(g_body_web.stop_reason == BODY_WEB_STOP_NONE);
  assert(MotorDriver_GetWebPulseCount() == 2U); /* A brief excursion is not latched. */

  start_web(); trace_enabled = false;
  g_imu_shadow.angular_rate_rads[0][0] = 30.0f/57.2957795f;
  advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS);
  assert(g_body_web.rate_dps[0] > 20.0f && g_body_web.response_metric > 5.0f);
  assert(fabsf(g_body_web.response_angle_deg-2.5f) < 0.001f);
  assert(Commissioning_IsWebActive() && !g_body_web.error_growth_pending);
  assert(MotorDriver_GetWebPulseCount() == 2U); /* Rate alone is not angle worsening. */

  for (unsigned interruption = 0U; interruption < 5U; ++interruption) {
    start_web(); trace_enabled = false;
    g_imu_shadow.roll_rad[0] = -3.2f/57.2957795f;
    advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS);
    assert(g_body_web.error_growth_pending); assert_off();
    if (interruption == 0U) { fake_seat.active_enabled = false; advance_web(10U); }
    if (interruption == 1U) { fake_tick += 501U; Commissioning_Task(true, true); }
    if (interruption == 2U) {
      g_imu_shadow.roll_rad[0] = -9.0f/57.2957795f; advance_web(10U);
    }
    if (interruption == 3U) {
      g_imu_shadow.angular_rate_rads[0][0] = 61.0f/57.2957795f; advance_web(10U);
    }
    if (interruption == 4U) { Commissioning_Stop(); advance_web(10U); }
    assert_off(); assert(!Commissioning_IsWebActive() && !MotorDriver_IsWebControlActive());
    assert(!g_body_web.error_growth_pending);
    assert(g_body_web.stop_reason != BODY_WEB_STOP_ERROR_GROWING);
    assert(MotorDriver_GetWebPulseCount() == 1U);
  }

  reset_commands(); trace_enabled = false;
  fresh_inputs(UINT32_MAX-(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS+BODY_WEB_START_HOLD_MS+200U));
  Commissioning_Task(true, true);
  g_imu_shadow.roll_rad[0] = -2.5f/57.2957795f;
  fake_seat.active_enabled = true;
  advance_web(10U+BODY_WEB_START_HOLD_MS);
  assert(MotorDriver_GetWebPulseCount() == 1U);
  g_imu_shadow.roll_rad[0] = -3.2f/57.2957795f;
  advance_web(BODY_WEB_MAX_PULSE_MS+BODY_WEB_COAST_MS);
  assert(g_body_web.error_growth_pending && fake_tick > UINT32_MAX-500U);
  advance_web(BODY_WEB_ERROR_GROWTH_HOLD_MS-1U);
  assert(Commissioning_IsWebActive() && fake_tick < 1000U); assert_off();
  advance_web(1U);
  assert(g_body_web.stop_reason == BODY_WEB_STOP_ERROR_GROWING);
  assert_off(); /* Freshness and angle confirmation survive tick wrap. */
}

static void test_boot_calibration_without_autostart(void)
{
  if (BODY_WEB_PD_MODE == 0) { return; }
  reset_commands();
  Commissioning_Init();
  g_imu_shadow.state = IMU_SHADOW_UNCALIBRATED;
  g_imu_shadow.calibrated_mask = 0U;
  fake_seat.valid = false;
  Commissioning_Task(true, true);
  assert(g_imu_shadow.state == IMU_SHADOW_CALIBRATING);
  assert_off(); assert(!Commissioning_IsWebActive());
  fresh_inputs(5100U); fake_seat.valid = false;
  g_imu_shadow.state = IMU_SHADOW_READY; g_imu_shadow.calibrated_mask = 1U;
  Commissioning_Task(true, true);
  assert_off(); assert(!auto_requested && !Commissioning_IsWebActive());
  /* Modern AUTO and old held ON cannot start after a power/watchdog reset. */
  fresh_inputs(5110U);
  fake_seat.active_override_valid = false;
  Commissioning_Task(true, true); assert_off();
  fake_seat.active_override_valid = true; fake_seat.active_enabled = true;
  advance_web(10U); assert_off(); assert(!Commissioning_IsWebActive());
  fake_seat.active_enabled = false; advance_web(10U);
  fake_seat.active_enabled = true; advance_web(10U);
  assert(Commissioning_IsWebActive()); assert_off();
  uint32_t cal_id = g_imu_shadow.calibration_id;
  assert(cal_id == 1U); /* ON did not re-zero. */
  Commissioning_Stop(); advance_web(10U); assert_off();
  assert(!Commissioning_IsWebActive());

  reset_commands(); Commissioning_Init();
  g_imu_shadow.state = IMU_SHADOW_FAILED;
  fake_seat.active_override_valid = false;
  Commissioning_Task(true, true);
  assert_off(); assert(!auto_requested && !auto_cal_pending);
}
static void start_off_cycle_commands(void)
{
  reset_commands(); trace_enabled = false;
  off_cycle_inhibit = false; /* New-boot bench state; legacy regressions use diag stop. */
  fake_seat.active_override_valid = false;
  advance_web(10U); assert_off(); assert(off_cycle_boot_default_seen);
  fake_seat.active_override_valid = true;
  advance_web(10U);
  assert(Commissioning_IsOffCycleActive() && MotorDriver_IsOffCycleActive());
  assert(fake_control_mode == CONTROL_MODE_MANUAL);
  assert_off(); assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
}

static void advance_off_without_command(uint32_t duration)
{
  uint32_t end = fake_tick+duration, received = fake_seat.received_tick_ms;
  while ((int32_t)(end-fake_tick) > 0) {
    uint32_t step = end-fake_tick;
    if (step > 10U) { step = 10U; }
    fresh_inputs(fake_tick+step); fake_seat.received_tick_ms = received;
    Commissioning_SafetyTick(fake_tick); Commissioning_Task(true, true);
  }
}

static void test_off_cycle_commands(void)
{
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0) {
    reset_commands(); off_cycle_inhibit = false; advance_web(5010U);
    assert_off(); assert(!Commissioning_IsOffCycleActive()); return;
  }
  start_off_cycle_commands();
  /* Two complete rounds: FL CCW/CW, FR CCW/CW, RL CCW/CW, RR CCW/CW. */
  for (unsigned step = 0U; step < 16U; ++step) {
    advance_web(MotorDriver_GetOffCycleRestRemainingMs()-1U);
    assert_off(); assert(MotorDriver_GetOffCycleRestRemainingMs() == 1U);
    advance_web(1U);
    MotorId id = (MotorId)((step % 8U)/2U);
    assert(fake_gpio.pins == (1U << (unsigned)id));
    assert(MotorDriver_GetState(id)->applied_command == (step%2U == 0U ? 0.4f : -0.4f));
    assert(g_off_cycle.pulses == step+1U && !Commissioning_IsWebActive());
    advance_web(199U); assert(MotorDriver_IsOffCycleOutputActive());
    advance_web(1U); assert_off();
    assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
  }
  assert(g_off_cycle.cycles == 2U && g_off_cycle.step == 0U);
  assert(strstr(fake_debug, "motor=FL,direction=CCW,duty_permille=400,requested_ms=200") != NULL);
  assert(strstr(fake_debug, "motor=RR,direction=CW,duty_permille=-400,requested_ms=200") != NULL);
  assert(strstr(fake_debug, "elapsed_ms=200,remaining_ms=0,outputs_off=1,next_wait_ms=5000") != NULL);
  assert(strstr(fake_debug, "#OFFCYCLE,output,diag=1,stage=START,") != NULL);
  assert(strstr(fake_debug, "#OFFCYCLE,pwm,diag=1,stage=START,") != NULL);
  assert(strstr(fake_debug, "#WEBPD,output,diag=1,") == NULL); /* Bench is not PD telemetry. */
  assert(Commissioning_HandleCommand("offcycle", "status", NULL, NULL));
  assert(strstr(fake_debug, "web_OFF_IS_NOT_STOP=1") != NULL);
  assert(Commissioning_HandleCommand("stop", NULL, NULL, NULL));
  advance_web(10010U); assert_off();
  assert(!Commissioning_IsOffCycleActive() && off_cycle_inhibit); /* Held explicit OFF cannot restart. */

  start_off_cycle_commands(); advance_web(5000U);
  fake_seat.active_enabled = true;
  advance_web(1U);
  assert_off(); assert(!Commissioning_IsOffCycleActive() && Commissioning_IsWebActive());
  assert(fake_control_mode == CONTROL_MODE_IMU_DAMPING); /* ON PD, not a second test owner. */
  assert(g_body_web.kp == 3.0f && g_body_web.kd == 0.15f);
  Commissioning_Stop();

  for (unsigned failure = 0U; failure < 8U; ++failure) {
    start_off_cycle_commands(); advance_web(5000U);
    fresh_inputs(fake_tick+10U);
    if (failure == 0U) { fake_seat.valid = false; }
    if (failure == 1U) { fake_seat.active_override_valid = false; }
    if (failure == 2U) { fake_seat.autonomy_protocol = false; }
    if (failure == 3U) { fake_body.valid = false; }
    if (failure == 4U) { ++g_imu_shadow.calibration_id; }
    if (failure == 5U) { MotorDriver_DisableAll(); }
    if (failure == 6U) { g_imu_shadow.roll_rad[0] = 9.0f/57.2957795f; }
    if (failure == 7U) { Fault_Set(FAULT_DEBUG_RX_OVERFLOW); }
    Commissioning_Task(true, true); assert_off();
    assert(!Commissioning_IsOffCycleActive() && g_off_cycle.blocked && off_cycle_inhibit);
    fake_seat.active_override_valid = true;
    g_imu_shadow.roll_rad[0] = 0.0f;
    advance_web(10010U); assert_off(); assert(!Commissioning_IsOffCycleActive());
  }

  reset_commands(); Commissioning_Init(); trace_enabled = false;
  fake_seat.active_override_valid = false; advance_web(5010U);
  assert_off(); assert(!Commissioning_IsOffCycleActive()); /* Default modern OFF never moves. */
  fake_seat.autonomy_protocol = false; fake_seat.active_override_valid = true;
  advance_web(5010U); assert_off(); assert(!Commissioning_IsOffCycleActive()); /* Legacy OFF also never moves. */
  fake_seat.autonomy_protocol = true; advance_web(10U);
  assert(Commissioning_IsOffCycleActive()); assert_off();
  Commissioning_Stop();

  /* STM32-only reset cannot inherit the gateway's pre-reset held OFF. */
  reset_commands(); Commissioning_Init(); trace_enabled = false;
  advance_web(10010U); assert_off(); assert(!Commissioning_IsOffCycleActive());
  assert(!off_cycle_boot_default_seen);
}

static void test_off_cycle_pause_resume_state_machine(void)
{
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0) { return; }
  start_off_cycle_commands(); advance_web(5000U); advance_web(50U);
  fake_seat.received_tick_ms = fake_tick-501U;
  Commissioning_Task(true, true);
  assert_off(); assert(Commissioning_IsOffCycleActive() && MotorDriver_IsOffCyclePaused());
  assert(g_off_cycle.paused == 1U && !g_off_cycle.blocked && !off_cycle_inhibit);
  assert(g_off_cycle.step == 0U && g_off_cycle.remaining_ms == 150U && g_off_cycle.pulses == 1U);
  assert(strstr(fake_debug, "#OFFCYCLE,paused,cause=COMMAND_AGE,trigger_age_ms=501,") != NULL);
  assert(Commissioning_HandleCommand("offcycle", "status", NULL, NULL));
  assert(strstr(fake_debug, "#OFFCYCLE,link,paused=1,remaining_ms=150,") != NULL);
  advance_web(1000U); assert_off(); assert(MotorDriver_IsOffCyclePaused()); /* Still inside 5 s rest. */
  fake_seat.received_tick_ms = fake_tick-501U;
  off_cycle_command_ms = fake_seat.received_tick_ms; /* Inject a driver-observed gap before fresh RX replaces it. */
  Commissioning_SafetyTick(fake_tick); /* A second gap resets qualification in IRQ. */
  fresh_inputs(fake_tick); Commissioning_Task(true, true);
  assert(g_off_cycle.recovery_ms == 0U);
  advance_web(3999U); assert_off(); assert(MotorDriver_GetOffCycleRestRemainingMs() == 1U);
  advance_web(1U); assert_off(); /* Resume admission is not a pulse. */
  assert(!MotorDriver_IsOffCyclePaused() && g_off_cycle.paused == 0U);
  advance_web(10U);
  assert(MotorDriver_IsOffCycleOutputActive() && fake_gpio.pins == 1U);
  assert(MotorDriver_GetState(MOTOR_FL)->applied_command == 0.4f);
  assert(g_commissioning.pulse_ms == 150U && g_off_cycle.pulses == 2U && g_off_cycle.step == 0U);
  advance_web(149U); assert(MotorDriver_IsOffCycleOutputActive());
  advance_web(1U); assert_off();
  assert(g_off_cycle.step == 1U && g_off_cycle.remaining_ms == 200U);
  assert(strstr(fake_debug, "motor=FL,direction=CCW,duty_permille=400,requested_ms=150") != NULL);
  advance_web(4999U); assert_off();
  advance_web(1U); assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  advance_web(200U); assert_off(); assert(g_off_cycle.step == 2U);
  advance_web(5000U); assert(fake_gpio.pins == 2U); /* Next motor, no skipped direction or replayed full dose. */
  Commissioning_Stop();

  /* Pause in a gap: recover the upcoming direction, not the previous pulse. */
  start_off_cycle_commands(); advance_web(5000U); advance_web(200U); assert(g_off_cycle.step == 1U);
  fake_seat.received_tick_ms = fake_tick-501U; Commissioning_Task(true, true);
  advance_web(5000U); assert_off();
  advance_web(10U); assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  assert(g_commissioning.pulse_ms == 200U && g_off_cycle.pulses == 2U);
  Commissioning_Stop();

  /* The frame can turn stale during the 1 ms EN preparation. Do not convert
   * that legitimate pause into the old permanent PULSE_REJECTED abort. */
  start_off_cycle_commands(); advance_web(4999U); advance_web(1U);
  advance_web(200U); advance_web(4999U);
  fresh_inputs(fake_tick+1U); fake_seat.received_tick_ms = fake_tick-500U;
  Commissioning_Task(true, true);
  assert_off(); assert(MotorDriver_IsOffCyclePaused() && Commissioning_IsOffCycleActive());
  assert(!off_cycle_inhibit && g_off_cycle.step == 1U && g_off_cycle.remaining_ms == 200U);
  assert(g_off_cycle.pulses == 1U); /* No rejected attempt counted or dose consumed. */
  advance_web(1000U); assert_off(); assert(MotorDriver_IsOffCyclePaused());
  advance_web(10U); assert_off(); assert(!MotorDriver_IsOffCyclePaused());
  advance_web(10U); assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  assert(g_off_cycle.pulses == 2U && g_commissioning.pulse_ms == 200U);
  Commissioning_Stop();

  start_off_cycle_commands(); advance_web(5000U);
  advance_off_without_command(6000U); /* Chassis keeps updating, UART does not. */
  assert_off(); assert(Commissioning_IsOffCycleActive() && MotorDriver_IsOffCyclePaused());
  assert(g_off_cycle.pulses == 1U && g_off_cycle.step == 1U && !g_off_cycle.blocked);
  assert(g_off_cycle.recovery_ms == 0U && g_off_cycle.command_age_ms >= 6000U);
  advance_web(1000U); assert_off(); assert(MotorDriver_IsOffCyclePaused());
  advance_web(10U); assert_off(); assert(!MotorDriver_IsOffCyclePaused());
  advance_web(10U); assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  assert(g_commissioning.pulse_ms == 200U && g_off_cycle.pulses == 2U);
  Commissioning_Stop();

  for (unsigned stop = 0U; stop < 5U; ++stop) {
    start_off_cycle_commands(); advance_web(5000U); advance_web(50U);
    fake_seat.received_tick_ms = fake_tick-501U; Commissioning_Task(true, true);
    assert(MotorDriver_IsOffCyclePaused());
    if (stop == 0U) { assert(Commissioning_HandleCommand("offcycle", "stop", NULL, NULL)); }
    if (stop == 1U) { MotorDriver_DisableAll(); }
    if (stop == 2U) { Fault_Set(FAULT_DEBUG_RX_OVERFLOW); }
    if (stop == 3U) { ++g_imu_shadow.calibration_id; }
    if (stop == 4U) { fake_seat.active_override_valid = false; }
    advance_web(10U); assert_off();
    assert(!Commissioning_IsOffCycleActive() && g_off_cycle.blocked && off_cycle_inhibit);
    fake_seat.active_override_valid = true;
    advance_web(10010U); assert_off(); assert(!Commissioning_IsOffCycleActive());
  }
  start_off_cycle_commands(); advance_web(5000U); advance_web(50U);
  fake_seat.received_tick_ms = fake_tick-501U; Commissioning_Task(true, true);
  fake_seat.active_enabled = true; advance_web(10U);
  assert_off(); assert(!Commissioning_IsOffCycleActive() && Commissioning_IsWebActive());
  assert(g_body_web.kp == 3.0f && g_body_web.kd == 0.15f);
  Commissioning_Stop();
}

static void test_final_profile_off_remains_stopped(void)
{
  if (BODY_WEB_PD_MODE == 0 || MOTOR_OFF_CYCLE_MODE != 0) { return; }
  start_web();
  assert(MotorDriver_IsWebOutputActive());
  fake_seat.active_enabled = false;
  advance_web(10U);
  assert_off();
  assert(!Commissioning_IsWebActive() && !Commissioning_IsOffCycleActive());
  uint32_t pulses_after_stop = MotorDriver_GetWebPulseCount();
  trace_enabled = false;
  advance_web(12000U); /* Fresh OFF over the old automatic-cycle gaps/window. */
  assert_off();
  assert(!Commissioning_IsWebActive() && !Commissioning_IsOffCycleActive());
  assert(MotorDriver_GetWebPulseCount() == pulses_after_stop);
  assert(strstr(fake_debug, "standalone=0,OFF_cycle=0,web_OFF_stops=1,") != NULL);
  assert(g_body_web.kp == BODY_WEB_DEFAULT_KP && g_body_web.kd == BODY_WEB_DEFAULT_KD);
}

int main(void)
{
  assert(driver_test_main() == 0);
  if (MOTOR_RESPONSE_TEST_MODE != 0) {
    test_one_use_permission();
    test_response_duty_cap();
    test_complete_without_repeating();
    test_arm_checks_and_drive_stop_scope();
  }
  if (BODY_PD_TEST_MODE != 0) { test_body_feedback_commands_and_pd(); }
  else {
    reset_commands();
    feedback_command("arm", NULL, NULL);
    feedback_command("pd", "1000", NULL);
    assert(!feedback_permit && g_commissioning.run_id == 0U);
    assert_off();
  }
  test_web_control();
  test_web_command_timeout_recovery();
  test_web_response_and_frequency_guards();
  test_web_angle_growth_confirmation_and_interruptions();
  test_boot_calibration_without_autostart();
  test_off_cycle_commands();
  test_off_cycle_pause_resume_state_machine();
  test_final_profile_off_remains_stopped();
  puts("response command/state-machine tests passed (mock sensors/hardware only)");
  return 0;
}
