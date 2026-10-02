#include "commissioning.h"

#include "app_main.h"
#include "body_pd.h"
#include "control.h"
#include "debug_log.h"
#include "fault.h"
#include "imu_shadow.h"
#include "main.h"
#include "motor.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

volatile CommissioningSnapshot g_commissioning;
volatile BodyFeedbackSnapshot g_body_feedback;
volatile BodyWebSnapshot g_body_web;
volatile OffCycleSnapshot g_off_cycle;
CommissioningRecord g_commissioning_records[COMMISSIONING_RECORD_COUNT];

static const char * const names[MOTOR_COUNT] = { "FL", "FR", "RL", "RR" };
static const uint8_t six_masks[6] = { 1U, 2U, 4U, 8U, 9U, 6U };
static uint32_t record_head;
static uint32_t record_index;
static uint32_t last_capture_ms;
static uint32_t last_trace_ms;
static uint32_t last_shadow_trace_ms;
static uint32_t last_shadow_state;
static volatile uint32_t phase_start_ms;
static uint32_t capture_duration_ms;
static uint32_t dump_offset;
static uint32_t dump_head;
static uint32_t dump_count;
static uint32_t pulse_elapsed_ms;
static int64_t previous_count[MOTOR_COUNT];
static int64_t drive_start[MOTOR_COUNT];
static bool trace_enabled;
static bool dump_active;
static bool six_active;
static bool quiet_only;
static bool actuators_available;
static bool imu_available;
static bool record_frozen;
static uint8_t probe_mask;
static uint8_t probe_next;
static bool response_permit;
static uint32_t response_permit_tick;
static bool response_run;
static uint32_t response_calibration_id;
static bool feedback_permit, feedback_run;
static uint32_t feedback_permit_tick, feedback_last_sample_ms, feedback_last_end_ms;
static uint32_t feedback_trial_start_ms, feedback_first_mask;
static bool feedback_pulse_seen;
static float feedback_first_duty;
static BodyPdContext feedback_context;
static BodyPdDecision feedback_decision;
static bool web_allow_start, web_run;
static bool auto_cal_pending, auto_requested, web_remote_requested;
static uint32_t web_last_sample_ms;
static BodyPdContext web_context;
static BodyPdDecision web_decision;
static bool web_feedback_pending, web_quiet_pending;
static uint32_t web_episode_pulses, web_quiet_since_ms, web_growth_since_ms;
static float web_episode_metric;
static bool off_cycle_inhibit, off_cycle_pulse_seen, off_cycle_boot_default_seen;

_Static_assert(sizeof(CommissioningRecord) == 160U, "Recheck commissioning RAM budget");
_Static_assert(COMMISSIONING_RECORD_COUNT > 0U, "Diagnostic ring cannot be empty");
_Static_assert(MOTOR_RESPONSE_PRE_MS + MOTOR_RESPONSE_MAX_PULSE_MS +
    MOTOR_RESPONSE_POST_MS + 2U * COMMISSIONING_CAPTURE_PERIOD_MS <
    COMMISSIONING_RECORD_COUNT * COMMISSIONING_CAPTURE_PERIOD_MS,
    "Response pre/drive/post records must fit without losing the pulse");
_Static_assert(MOTOR_RESPONSE_PRE_MS + BODY_PD_MAX_RUN_MS + MOTOR_RESPONSE_POST_MS +
    2U * COMMISSIONING_CAPTURE_PERIOD_MS <
    COMMISSIONING_RECORD_COUNT * COMMISSIONING_CAPTURE_PERIOD_MS,
    "Finite feedback trial must fit in the raw ring");

static void Diag_PrintSummary(void);
static void Diag_OffCycleStatus(void);

static int32_t Diag_Int(float value)
{
  if (!isfinite(value)) { return 0; }
  if (value >= (float)INT32_MAX) { return INT32_MAX; }
  if (value <= (float)INT32_MIN) { return INT32_MIN; }
  return (int32_t)value;
}

static uint32_t Diag_AddTravel(uint32_t total, int64_t delta)
{
  uint64_t magnitude = delta >= 0 ? (uint64_t)delta :
      (uint64_t)(-(delta + 1LL)) + 1ULL;
  if (magnitude >= (uint64_t)(UINT32_MAX - total)) { return UINT32_MAX; }
  return total + (uint32_t)magnitude;
}

/* newlib-nano need not have long-long printf enabled. */
static void Diag_CountText(int64_t value, char text[22])
{
  char reverse[20];
  uint32_t length = 0U;
  uint32_t out = 0U;
  uint64_t magnitude = value >= 0 ? (uint64_t)value :
      (uint64_t)(-(value + 1LL)) + 1ULL;
  do
  {
    reverse[length++] = (char)('0' + magnitude % 10ULL);
    magnitude /= 10ULL;
  } while (magnitude != 0ULL);
  if (value < 0) { text[out++] = '-'; }
  while (length > 0U) { text[out++] = reverse[--length]; }
  text[out] = '\0';
}

static bool Diag_ParseU32(const char *text, uint32_t *value)
{
  char *end;
  unsigned long parsed;
  if ((text == NULL) || (*text < '0') || (*text > '9')) { return false; }
  errno = 0;
  parsed = strtoul(text, &end, 10);
  if ((errno != 0) || (*end != '\0') || (parsed > UINT32_MAX)) { return false; }
  *value = (uint32_t)parsed;
  return true;
}

static bool Diag_ParseDuty(const char *text, float max_abs, float *value)
{
  char *end;
  if (text == NULL) { return false; }
  errno = 0;
  *value = strtof(text, &end) / 100.0f;
  return (errno == 0) && (end != text) && (*end == '\0') && isfinite(*value) &&
      (fabsf(*value) > 0.0f) && (fabsf(*value) <= max_abs);
}

static bool Diag_ParseFloat(const char *text, float *value)
{
  char *end;
  if (text == NULL) { return false; }
  errno = 0;
  *value = strtof(text, &end);
  return errno == 0 && end != text && *end == '\0' && isfinite(*value);
}

static uint8_t Diag_Mask(const char *name)
{
  if (name == NULL) { return 0U; }
  if (strcmp(name, "fl") == 0) { return 1U; }
  if (strcmp(name, "fr") == 0) { return 2U; }
  if (strcmp(name, "rl") == 0) { return 4U; }
  if (strcmp(name, "rr") == 0) { return 8U; }
  if (strcmp(name, "flrr") == 0) { return 9U; }
  if (strcmp(name, "frrl") == 0) { return 6U; }
  return 0U;
}

static bool Diag_ResponseMaskAllowed(uint8_t mask)
{
  return (mask == 0x01U) || (mask == 0x02U) || (mask == 0x04U) ||
      (mask == 0x08U) || (mask == 0x09U) || (mask == 0x06U);
}

static bool Diag_SetLabel(const char *label)
{
  uint32_t index;
  if ((label == NULL) || (*label == '\0') || (strlen(label) >= 24U)) { return false; }
  for (index = 0U; label[index] != '\0'; ++index)
  {
    char c = label[index];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '_' || c == '-')) { return false; }
  }
  strcpy((char *)g_commissioning.label, label);
  return true;
}

static void Diag_Event(const char *event)
{
  DebugLog_Printf("#DIAG,%s,run=%lu,t=%lu,label=%s,phase=%lu,step=%lu,mask=%lu,fault=0x%08lX\r\n",
      event, (unsigned long)g_commissioning.run_id, (unsigned long)HAL_GetTick(),
      (const char *)g_commissioning.label, (unsigned long)g_commissioning.phase,
      (unsigned long)g_commissioning.step, (unsigned long)g_commissioning.drive_mask,
      (unsigned long)Fault_GetFlags());
}

static void Diag_Status(void)
{
  Diag_Event("status");
  Diag_OffCycleStatus();
  DebugLog_Printf("#DIAG,records=%lu,overwritten=%lu,trace_skipped=%lu,ttl_drop=%lu,uno_drop=%lu,loop_max_us=%lu,deadline_hit=%lu\r\n",
      (unsigned long)g_commissioning.stored_records,
      (unsigned long)g_commissioning.overwritten_records,
      (unsigned long)g_commissioning.trace_skipped,
      (unsigned long)DebugLog_GetDroppedByteCount(),
      (unsigned long)UNO_UART_GetDropCount(),
      (unsigned long)g_commissioning.max_loop_interval_us,
      (unsigned long)g_commissioning.deadline_fired);
}

static void Diag_ShadowStatus(void)
{
  unsigned sensor;
  DebugLog_Printf("#IMUCAL,state=%lu,flags=0x%lX,id=%lu,n_chassis=%lu,n_seat_packets=%lu,dt_chassis_ms=%lu,dt_seat_rx_ms=%lu,calibrated_mask=%lu,outputs=%s\r\n",
      (unsigned long)g_imu_shadow.state, (unsigned long)g_imu_shadow.flags,
      (unsigned long)g_imu_shadow.calibration_id,
      (unsigned long)g_imu_shadow.calibration_samples[0],
      (unsigned long)g_imu_shadow.calibration_samples[1],
      (unsigned long)g_imu_shadow.dt_ms[0], (unsigned long)g_imu_shadow.dt_ms[1],
      (unsigned long)g_imu_shadow.calibrated_mask,
      MotorDriver_AreAllDisabled() ? "OFF" : "ON");
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    DebugLog_Printf("#IMUCAL,sensor=%u,bias_mdps=%ld/%ld/%ld,rest_mg=%ld/%ld/%ld,accel_std_mmps2=%ld,gyro_std_mdps=%ld\r\n",
        sensor,
        (long)Diag_Int(g_imu_shadow.gyro_bias_rads[sensor][0] / 0.00001745329252f),
        (long)Diag_Int(g_imu_shadow.gyro_bias_rads[sensor][1] / 0.00001745329252f),
        (long)Diag_Int(g_imu_shadow.gyro_bias_rads[sensor][2] / 0.00001745329252f),
        (long)Diag_Int(g_imu_shadow.rest_accel_mps2[sensor][0] / 0.00980665f),
        (long)Diag_Int(g_imu_shadow.rest_accel_mps2[sensor][1] / 0.00980665f),
        (long)Diag_Int(g_imu_shadow.rest_accel_mps2[sensor][2] / 0.00980665f),
        (long)Diag_Int(g_imu_shadow.accel_std_mps2[sensor] * 1000.0f),
        (long)Diag_Int(g_imu_shadow.gyro_std_rads[sensor] / 0.00001745329252f));
  }
}

static void Diag_ShadowTrace(const CommissioningRecord *record)
{
  if ((IMU_PD_SHADOW_MODE == 0) ||
      ((record->time_ms - last_shadow_trace_ms) < IMU_SHADOW_TRACE_PERIOD_MS)) { return; }
  last_shadow_trace_ms = record->time_ms;
  if (DebugLog_GetFreeByteCount() < 512U) { ++g_commissioning.trace_skipped; return; }
  DebugLog_Printf("P,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%ld,%ld,%ld\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)record->index,
      (unsigned long)g_imu_shadow.time_ms, (unsigned long)g_imu_shadow.state,
      (unsigned long)g_imu_shadow.flags, (unsigned long)g_imu_shadow.calibration_id,
      (unsigned long)g_imu_shadow.dt_ms[0], (unsigned long)g_imu_shadow.dt_ms[1],
      (unsigned long)g_imu_shadow.age_ms[0], (unsigned long)g_imu_shadow.age_ms[1],
      (unsigned long)g_imu_shadow.rx_skew_ms, (unsigned long)g_imu_shadow.last_pd_ms,
      (long)Diag_Int(g_imu_shadow.error[1] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.error[2] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.error[0] * 1000.0f),
      (long)Diag_Int(g_imu_shadow.rate[1] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.rate[2] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.rate[0] * 1000.0f),
      (unsigned long)g_imu_shadow.virtual_mask,
      (long)Diag_Int(g_imu_shadow.selected_duty[0] * 1000.0f),
      (long)Diag_Int(g_imu_shadow.selected_duty[1] * 1000.0f),
      (long)Diag_Int(g_imu_shadow.selected_duty[2] * 1000.0f),
      (long)Diag_Int(g_imu_shadow.selected_duty[3] * 1000.0f));
}

static void Diag_PrintRecord(const CommissioningRecord *record)
{
  char count[MOTOR_COUNT][22];
  uint32_t index;
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    Diag_CountText(record->encoder_count[index], count[index]);
  }
  DebugLog_Printf("D,%lu,%lu,%lu,%u,%u,%u,%d,%u,%u,%u,%lu,%lu\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)record->index,
      (unsigned long)record->time_ms, record->phase, record->step,
      record->drive_mask, record->requested_permille, record->enabled_mask,
      record->ab_bits, record->valid_bits, (unsigned long)record->faults,
      (unsigned long)record->loop_interval_us);
  DebugLog_Printf("E,%lu,%lu,%lu,%lu,%lu,%lu,%s,%s,%s,%s,%ld,%ld,%ld,%ld,%d,%d,%d,%d\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)record->index,
      (unsigned long)record->encoder_raw[0], (unsigned long)record->encoder_raw[1],
      (unsigned long)record->encoder_raw[2], (unsigned long)record->encoder_raw[3],
      count[0], count[1], count[2], count[3],
      (long)record->encoder_delta[0], (long)record->encoder_delta[1],
      (long)record->encoder_delta[2], (long)record->encoder_delta[3],
      record->applied_permille[0], record->applied_permille[1],
      record->applied_permille[2], record->applied_permille[3]);
  DebugLog_Printf("C,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)record->index,
      (unsigned long)record->chassis_time_ms,
      (long)record->chassis_accel_mg[0], (long)record->chassis_accel_mg[1],
      (long)record->chassis_accel_mg[2], (long)record->chassis_gyro_mdps[0],
      (long)record->chassis_gyro_mdps[1], (long)record->chassis_gyro_mdps[2]);
  DebugLog_Printf("S,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)record->index,
      (unsigned long)record->seat_sequence, (unsigned long)record->seat_time_ms,
      (long)record->seat_accel_mg[0], (long)record->seat_accel_mg[1],
      (long)record->seat_accel_mg[2], (long)record->seat_gyro_mdps[0],
      (long)record->seat_gyro_mdps[1], (long)record->seat_gyro_mdps[2]);
}

/* Live only. The historical ring retains raw C/S inputs for later analysis. */
static void Diag_ResponseTrace(const CommissioningRecord *r)
{
  if ((!response_run && !feedback_run && !web_run) || (DebugLog_GetFreeByteCount() < 256U)) { return; }
  DebugLog_Printf("R,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%u,%u,%d,%d,%d,%d\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)r->index,
      (unsigned long)r->time_ms, (unsigned long)g_imu_shadow.state,
      (unsigned long)g_imu_shadow.calibration_id, (unsigned long)g_imu_shadow.flags,
      (long)Diag_Int(g_imu_shadow.roll_rad[0] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.pitch_rad[0] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.roll_rad[1] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.pitch_rad[1] * 57295.7795f),
      (long)Diag_Int(g_imu_shadow.vertical_linear_mps2[0] * 1000.0f),
      (long)Diag_Int(g_imu_shadow.vertical_linear_mps2[1] * 1000.0f),
      (unsigned long)g_imu_shadow.dt_ms[0], (unsigned long)g_imu_shadow.dt_ms[1],
      (unsigned long)g_imu_shadow.age_ms[0], (unsigned long)g_imu_shadow.age_ms[1],
      MotorDriver_IsResponsePulseActive() ? 1U : 0U, r->enabled_mask,
      r->applied_permille[0], r->applied_permille[1],
      r->applied_permille[2], r->applied_permille[3]);
}

static void Diag_FeedbackTrace(const CommissioningRecord *r)
{
  if (!feedback_run || DebugLog_GetFreeByteCount() < 256U) { return; }
  DebugLog_Printf("B,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%lu,%u,%u,%lu,%lu,%u,%d,%d,%d,%d,%lu\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)r->index,
      (unsigned long)r->time_ms, (unsigned long)g_body_feedback.mode,
      (unsigned long)g_body_feedback.calibration_id,
      (long)Diag_Int(g_body_feedback.error_deg[0]*1000.0f),
      (long)Diag_Int(g_body_feedback.error_deg[1]*1000.0f),
      (long)Diag_Int(g_body_feedback.rate_dps[0]*1000.0f),
      (long)Diag_Int(g_body_feedback.rate_dps[1]*1000.0f),
      (long)Diag_Int(g_body_feedback.demand_dps[0]*1000.0f),
      (long)Diag_Int(g_body_feedback.demand_dps[1]*1000.0f),
      (unsigned long)g_body_feedback.requested_mask,
      (long)Diag_Int(g_body_feedback.projected_duty*1000.0f),
      (unsigned long)g_body_feedback.requested_pulse_ms,
      MotorDriver_IsFeedbackWindowActive() ? 1U : 0U,
      MotorDriver_IsResponsePulseActive() ? 1U : 0U,
      (unsigned long)MotorDriver_GetFeedbackPulseCount(),
      (unsigned long)MotorDriver_GetFeedbackOnBudgetMs(), r->enabled_mask,
      r->applied_permille[0], r->applied_permille[1],
      r->applied_permille[2], r->applied_permille[3],
      (unsigned long)(r->time_ms - g_imu_shadow.pose_time_ms[0]));
}

static void Diag_WebTrace(const CommissioningRecord *r)
{
  if (!Commissioning_IsWebActive() || DebugLog_GetFreeByteCount() < 256U) { return; }
  DebugLog_Printf("A,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%u,%d,%d,%d,%d,%lu,%lu,%lu,%u\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)r->index, (unsigned long)r->time_ms,
      (unsigned long)g_body_web.enabled, (unsigned long)g_body_web.blocked, (unsigned long)g_body_web.calibration_id,
      (long)Diag_Int(g_body_web.error_deg[0]*1000.0f), (long)Diag_Int(g_body_web.error_deg[1]*1000.0f),
      (long)Diag_Int(g_body_web.rate_dps[0]*1000.0f), (long)Diag_Int(g_body_web.rate_dps[1]*1000.0f),
      (long)Diag_Int(g_body_web.demand_dps[0]*1000.0f), (long)Diag_Int(g_body_web.demand_dps[1]*1000.0f),
      (unsigned long)g_body_web.requested_mask, (long)Diag_Int(g_body_web.projected_duty*1000.0f),
      r->enabled_mask, r->applied_permille[0], r->applied_permille[1], r->applied_permille[2], r->applied_permille[3],
      (unsigned long)g_body_web.control_updates, (unsigned long)(r->time_ms-r->seat_time_ms),
      (unsigned long)(r->time_ms-g_imu_shadow.pose_time_ms[0]), web_remote_requested);
}

static void Diag_Capture(uint32_t now)
{
  CommissioningRecord record = { 0 };
  const Mpu6050Sample *chassis = MPU6050_GetLatest();
  UnoControlCommand seat = { 0 };
  uint32_t index;
  uint32_t interval = App_GetLastControlIntervalUs();
  (void)UNO_UART_GetControlCommand(&seat);
  /* RX IRQ may publish a packet after the caller sampled its clock. */
  now = HAL_GetTick();
  if (chassis != NULL)
  {
    g_commissioning.chassis = *chassis;
    record.chassis_time_ms = chassis->timestamp_ms;
    if (chassis->valid) { record.valid_bits |= 1U; }
    if (chassis->valid && imu_available &&
        ((now - chassis->timestamp_ms) <= IMU_DATA_TIMEOUT_MS)) { record.valid_bits |= 4U; }
    memcpy(record.chassis_accel_mg, chassis->accel_mg, sizeof(record.chassis_accel_mg));
    memcpy(record.chassis_gyro_mdps, chassis->gyro_mdps, sizeof(record.chassis_gyro_mdps));
  }
  g_commissioning.seat = seat;
  record.seat_sequence = seat.sequence;
  record.seat_time_ms = seat.received_tick_ms;
  if (seat.valid && seat.seat_imu_valid) { record.valid_bits |= 2U; }
  if (seat.valid && seat.seat_imu_valid &&
      ((now - seat.received_tick_ms) <= ACTIVE_IMU_TIMEOUT_MS)) { record.valid_bits |= 8U; }
  for (index = 0U; index < 3U; ++index)
  {
    record.seat_accel_mg[index] = Diag_Int(seat.seat_accel_mps2[index] / 0.00980665f);
    record.seat_gyro_mdps[index] = Diag_Int(seat.seat_gyro_rads[index] / 0.00001745329252f);
  }
  record.index = record_index++;
  record.time_ms = now;
  record.phase = (uint8_t)g_commissioning.phase;
  record.step = (uint8_t)g_commissioning.step;
  record.drive_mask = (uint8_t)g_commissioning.drive_mask;
  record.requested_permille = (int16_t)(g_commissioning.requested_duty * 1000.0f);
  record.faults = Fault_GetFlags();
  record.loop_interval_us = interval;
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    EncoderHardwareSnapshot hardware;
    const MotorState *motor = MotorDriver_GetState((MotorId)index);
    (void)Encoder_ReadHardwareSnapshot((MotorId)index, &hardware);
    g_commissioning.encoder_hardware[index] = hardware;
    record.encoder_raw[index] = hardware.cnt;
    record.encoder_count[index] = Encoder_GetRelativeCount((MotorId)index);
    record.encoder_delta[index] = Encoder_GetDelta((MotorId)index);
    record.ab_bits |= (uint8_t)(hardware.ab << (index * 2U));
    if ((motor != NULL) && motor->enabled)
    {
      record.enabled_mask |= (uint8_t)(1U << index);
      record.applied_permille[index] = (int16_t)(motor->applied_command * 1000.0f);
    }
  }
  g_commissioning.time_ms = now;
  g_commissioning.faults = record.faults;
  g_commissioning.debug_dropped_bytes = DebugLog_GetDroppedByteCount();
  g_commissioning.telemetry_drops = UNO_UART_GetDropCount();
  g_commissioning.control_overruns = App_GetControlOverrunCount();
  if (interval > g_commissioning.max_loop_interval_us)
  {
    g_commissioning.max_loop_interval_us = interval;
  }
  g_commissioning.latest = record;
  if (!record_frozen)
  {
    g_commissioning_records[record_head] = record;
    record_head = (record_head + 1U) % COMMISSIONING_RECORD_COUNT;
    if (g_commissioning.stored_records < COMMISSIONING_RECORD_COUNT)
    {
      ++g_commissioning.stored_records;
    }
    else { ++g_commissioning.overwritten_records; }
    if ((g_commissioning.phase == DIAG_COMPLETE) ||
        (g_commissioning.phase == DIAG_ABORTED)) { record_frozen = true; }
  }
  if (trace_enabled && ((now - last_trace_ms) >= COMMISSIONING_TRACE_PERIOD_MS))
  {
    last_trace_ms = now;
    if (DebugLog_GetFreeByteCount() >= ((feedback_run || web_run) ? 1024U : 800U))
    {
      Diag_PrintRecord(&record);
      Diag_FeedbackTrace(&record); /* Feedback diagnostics precede optional shadow rows. */
      Diag_WebTrace(&record);
      Diag_ShadowTrace(&record); /* Live only: never attach current PD to an old dump. */
      Diag_ResponseTrace(&record);
    }
    else { ++g_commissioning.trace_skipped; }
  }
}

bool Commissioning_IsDriving(void)
{
  return (COMMISSIONING_MODE != 0) && ((g_commissioning.phase == DIAG_DRIVE) ||
      (g_commissioning.phase == DIAG_RESPONSE_DRIVE) ||
      (g_commissioning.phase == DIAG_FEEDBACK_RUN && MotorDriver_IsResponsePulseActive()) ||
      Commissioning_IsWebActive() || Commissioning_IsOffCycleActive());
}

bool Commissioning_IsWebActive(void)
{ return g_commissioning.phase == DIAG_WEB_BODY_PD && g_body_web.enabled != 0U; }

bool Commissioning_IsOffCycleActive(void)
{ return g_commissioning.phase == DIAG_OFF_CYCLE && g_off_cycle.enabled != 0U; }

static bool Diag_FeedbackPhase(void)
{
  return g_commissioning.phase == DIAG_FEEDBACK_PRE ||
      g_commissioning.phase == DIAG_FEEDBACK_RUN || g_commissioning.phase == DIAG_FEEDBACK_POST;
}

static bool Diag_ResponsePhase(void)
{
  return (g_commissioning.phase == DIAG_RESPONSE_WAIT) ||
      (g_commissioning.phase == DIAG_RESPONSE_DRIVE) ||
      (g_commissioning.phase == DIAG_RESPONSE_SETTLE);
}

bool Commissioning_HasBlockingFaults(void)
{
  if (!Commissioning_IsWebActive() && g_off_cycle.blocked != 0U) { return true; }
  if (BODY_WEB_PD_MODE != 0 && g_body_web.blocked != 0U) { return true; }
  return (BODY_WEB_PD_MODE != 0 || Diag_ResponsePhase() || Diag_FeedbackPhase()) ?
      MotorDriver_ResponseBlockingFaults() != 0U :
      Fault_HasCritical();
}

bool Commissioning_IsBusy(void)
{
  return (g_commissioning.phase == DIAG_QUIET) || Commissioning_IsDriving() ||
      (g_commissioning.phase == DIAG_SETTLE) ||
      (g_commissioning.phase == DIAG_CAPTURE) || (g_commissioning.phase == DIAG_PROBE) ||
      Diag_ResponsePhase() || Diag_FeedbackPhase();
}

void Commissioning_Stop(void)
{
  bool was_busy = Commissioning_IsBusy();
  bool was_driving = Commissioning_IsDriving();
  off_cycle_inhibit = true; /* Held OFF heartbeats cannot undo a TTL/emergency stop. */
  off_cycle_pulse_seen = false;
  g_off_cycle.paused = g_off_cycle.recovery_ms = 0U;
  if (Commissioning_IsOffCycleActive()) {
    g_off_cycle.enabled = 0U; g_off_cycle.blocked = 1U;
    g_off_cycle.stop_reason = OFF_CYCLE_STOP_EXTERNAL;
  }
  response_permit = false;
  feedback_permit = false;
  web_allow_start = false;
  auto_cal_pending = auto_requested = web_remote_requested = false;
  web_feedback_pending = false;
  g_body_web.error_growth_pending = g_body_web.error_growth_elapsed_ms = 0U;
  if (Commissioning_IsWebActive()) {
    g_body_web.enabled = 0U; g_body_web.blocked = 1U; g_body_web.stop_reason = 7U;
    (void)Control_SetMode(CONTROL_MODE_MANUAL);
  }
  /* Clear DRIVE before disabling outputs so the tick guard cannot race a restart. */
  g_commissioning.phase = was_busy ? DIAG_ABORTED : g_commissioning.phase;
  MotorDriver_DisableAll();
  six_active = false;
  dump_active = false;
  ImuShadow_CancelCalibration();
  if (was_driving)
  {
    pulse_elapsed_ms = HAL_GetTick() - phase_start_ms;
    Diag_PrintSummary();
  }
  if (was_busy) { Diag_Event("stopped"); }
}

void Commissioning_SafetyTick(uint32_t now_ms)
{
  MotorDriver_ResponseSafetyTick(now_ms);
  if ((g_commissioning.phase == DIAG_DRIVE || g_commissioning.phase == DIAG_RESPONSE_DRIVE) &&
      ((uint32_t)(now_ms - phase_start_ms) >= g_commissioning.pulse_ms))
  {
    /* IRQ guard is independent of foreground I2C/formatting/CLI work. */
    MotorDriver_DisableAll();
    g_commissioning.deadline_fired = 1U;
  }
}

static void Diag_Abort(FaultFlag fault, const char *reason)
{
  bool was_driving = Commissioning_IsDriving();
  g_commissioning.phase = DIAG_ABORTED;
  response_permit = false;
  feedback_permit = false;
  MotorDriver_DisableAll();
  six_active = false;
  if (fault != FAULT_NONE) { Fault_Set(fault); }
  DebugLog_Printf("#DIAG,abort_reason=%s\r\n", reason);
  if (was_driving)
  {
    pulse_elapsed_ms = HAL_GetTick() - phase_start_ms;
    Diag_PrintSummary();
  }
  Diag_Event("aborted");
}

static bool Diag_ResponseReady(void)
{
#if MOTOR_RESPONSE_TEST_MODE == 0
  return false;
#else
  const Mpu6050Sample *body = MPU6050_GetLatest();
  UnoControlCommand seat = { 0 };
  uint32_t now, sensor;
  (void)UNO_UART_GetControlCommand(&seat);
  now = HAL_GetTick();
  if ((MOTOR_RESPONSE_TEST_MODE == 0) || !actuators_available || !imu_available ||
      (MotorDriver_ResponseBlockingFaults() != 0U) || (body == NULL) ||
      !body->valid || ((now - body->timestamp_ms) > IMU_DATA_TIMEOUT_MS) ||
      !seat.valid || !seat.seat_imu_valid || seat.active_enabled ||
      ((now - seat.received_tick_ms) > ACTIVE_IMU_TIMEOUT_MS) ||
      (g_imu_shadow.state != IMU_SHADOW_READY) ||
      ((g_imu_shadow.flags & (SHADOW_CHASSIS_FRESH | SHADOW_SEAT_FRESH |
          SHADOW_CALIBRATED)) != (SHADOW_CHASSIS_FRESH | SHADOW_SEAT_FRESH |
          SHADOW_CALIBRATED)) ||
      ((now - g_imu_shadow.time_ms) > COMMISSIONING_MAX_LOOP_GAP_MS) ||
      ((g_imu_shadow.flags & SHADOW_NONFINITE) != 0U)) { return false; }
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    if (!isfinite(g_imu_shadow.roll_rad[sensor]) ||
        !isfinite(g_imu_shadow.pitch_rad[sensor]) ||
        !isfinite(g_imu_shadow.vertical_linear_mps2[sensor])) { return false; }
  }
  return true;
#endif
}

static bool Diag_BodyReady(bool allow_active)
{
#if (BODY_PD_TEST_MODE == 0) && (BODY_WEB_PD_MODE == 0)
  (void)allow_active;
  return false;
#else
  const Mpu6050Sample *body = MPU6050_GetLatest();
  UnoControlCommand command = {0};
  uint32_t now;
  (void)UNO_UART_GetControlCommand(&command);
  now = HAL_GetTick();
  if (!actuators_available || !imu_available ||
      MotorDriver_ResponseBlockingFaults() != 0U || body == NULL || !body->valid ||
      (uint32_t)(now - body->timestamp_ms) > BODY_PD_FRESH_MS ||
      g_imu_shadow.state != IMU_SHADOW_READY ||
      (g_imu_shadow.calibrated_mask & 1U) == 0U ||
      (g_imu_shadow.flags & SHADOW_CHASSIS_FRESH) == 0U ||
      g_imu_shadow.pose_time_ms[0] != body->timestamp_ms ||
      (uint32_t)(now - g_imu_shadow.time_ms) > BODY_PD_HEARTBEAT_MS ||
      (!allow_active && command.valid && command.active_enabled)) { return false; }
  /* Seat freshness is NOT a chassis feedback clock. Seat is recorded only. */
  for (unsigned axis = 0U; axis < 2U; ++axis)
  {
    float pose = axis == 0U ? g_imu_shadow.roll_rad[0] : g_imu_shadow.pitch_rad[0];
    if (!isfinite(pose) || !isfinite(g_imu_shadow.angular_rate_rads[0][axis])) { return false; }
  }
  return true;
#endif
}

static bool Diag_FeedbackReady(void) { return Diag_BodyReady(false); }

static bool Diag_BodyReference(void)
{
  float a[3], norm;
  if (g_body_feedback.calibration_id == g_imu_shadow.calibration_id) { return true; }
  /* A status query must not silently re-anchor a running trial after an epoch
   * change; the task must observe that change and revoke the trial first. */
  if (Diag_FeedbackPhase() || Commissioning_IsWebActive() || Commissioning_IsOffCycleActive()) { return false; }
  for (unsigned axis = 0U; axis < 3U; ++axis) { a[axis] = g_imu_shadow.rest_accel_mps2[0][axis]; }
  norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  if (!isfinite(norm) || norm < 1.0f) { return false; }
  g_body_feedback.reference_deg[0] = atan2f(-a[1], -a[2]) * 57.2957795f;
  g_body_feedback.reference_deg[1] = atan2f(a[0], sqrtf(a[1]*a[1]+a[2]*a[2])) * 57.2957795f;
  g_body_feedback.offset_deg[0] = g_body_feedback.offset_deg[1] = 0.0f;
  g_body_feedback.calibration_id = g_imu_shadow.calibration_id;
  g_body_feedback.direction_checked = g_body_feedback.p_checked = 0U;
  feedback_permit = false;
  return true;
}

static bool Diag_FeedbackReference(void)
{ return Diag_FeedbackReady() && Diag_BodyReference(); }

static bool Diag_FeedbackDecision(void)
{
  float pose[2] = {g_imu_shadow.roll_rad[0]*57.2957795f, g_imu_shadow.pitch_rad[0]*57.2957795f};
  float target[2], rate[2];
  uint32_t sample_ms = g_imu_shadow.pose_time_ms[0];
  for (unsigned axis = 0U; axis < 2U; ++axis)
  {
    target[axis] = g_body_feedback.reference_deg[axis] + g_body_feedback.offset_deg[axis];
    rate[axis] = g_imu_shadow.angular_rate_rads[0][axis] * 57.2957795f;
    if (fabsf(pose[axis] - g_body_feedback.reference_deg[axis]) > BODY_PD_MAX_TILT_DEG ||
        fabsf(rate[axis]) > BODY_PD_MAX_RATE_DPS) { return false; }
    g_body_feedback.target_deg[axis] = target[axis];
  }
  if (feedback_context.seen && sample_ms == feedback_last_sample_ms) { return true; }
  if (!BodyPd_Step(&feedback_context, (BodyPdMode)g_body_feedback.mode, sample_ms,
                   pose, target, rate, &feedback_decision)) { return false; }
  feedback_last_sample_ms = sample_ms;
  for (unsigned axis = 0U; axis < 2U; ++axis)
  {
    g_body_feedback.error_deg[axis] = feedback_decision.error_deg[axis];
    g_body_feedback.rate_dps[axis] = feedback_decision.rate_dps[axis];
    g_body_feedback.demand_dps[axis] = feedback_decision.demand_dps[axis];
  }
  g_body_feedback.requested_mask = feedback_decision.mask;
  g_body_feedback.projected_duty = feedback_decision.projected_duty;
  g_body_feedback.requested_pulse_ms = feedback_decision.pulse_ms;
  return true;
}

static float Diag_FeedbackErrorNorm(void)
{
  float r = g_body_feedback.error_deg[0], p = g_body_feedback.error_deg[1];
  return sqrtf(r*r + p*p);
}

static void Diag_FeedbackTask(void)
{
  uint32_t now, elapsed, remaining, pulse_ms;
  if (!Diag_FeedbackReady() || g_body_feedback.calibration_id != g_imu_shadow.calibration_id ||
      !Diag_FeedbackDecision())
  { Diag_Abort(FAULT_NONE, "feedback: stale/invalid chassis, calibration, ACTIVE or trial pose/rate bound"); return; }
  now = HAL_GetTick();
  elapsed = now - phase_start_ms;
  if (g_commissioning.phase == DIAG_FEEDBACK_PRE && elapsed >= MOTOR_RESPONSE_PRE_MS)
  {
    g_body_feedback.error_norm_before = Diag_FeedbackErrorNorm();
    feedback_trial_start_ms = now;
    feedback_last_end_ms = now;
    feedback_pulse_seen = false;
    feedback_first_mask = 0U;
    g_commissioning.phase = DIAG_FEEDBACK_RUN;
    phase_start_ms = now;
    if (!MotorDriver_BeginFeedbackWindow(g_body_feedback.run_ms, g_imu_shadow.pose_time_ms[0]))
    { Diag_Abort(FAULT_NONE, "feedback: whole-trial lease rejected"); return; }
    Diag_Event("feedback_active");
  }
  if (g_commissioning.phase == DIAG_FEEDBACK_RUN)
  {
    if (!MotorDriver_IsFeedbackWindowActive())
    {
      if (MotorDriver_GetFeedbackStopReason() != MOTOR_FEEDBACK_DEADLINE)
      { Diag_Abort(FAULT_NONE, "feedback: trial revoked; no automatic restart"); return; }
      MotorDriver_DisableAll();
      g_commissioning.phase = DIAG_FEEDBACK_POST;
      g_commissioning.deadline_fired = 1U;
      phase_start_ms = now;
      Diag_Event("feedback_coast");
      return;
    }
    if (!MotorDriver_FeedbackHeartbeat(g_imu_shadow.pose_time_ms[0]))
    { Diag_Abort(FAULT_NONE, "feedback: heartbeat rejected"); return; }
    if (feedback_pulse_seen && !MotorDriver_IsResponsePulseActive())
    { feedback_last_end_ms = now; feedback_pulse_seen = false; }
    if (MotorDriver_IsResponsePulseActive())
    {
      /* P/PD is evaluated on new body samples even while the pulse is held.
       * Reaching the deadband or requesting a reversal coasts before a new pair. */
      if (g_body_feedback.mode != BODY_PD_VERIFY &&
          (feedback_decision.mask == 0U ||
           (feedback_decision.mask == g_commissioning.drive_mask &&
            feedback_decision.signed_duty * g_commissioning.requested_duty < 0.0f)))
      { MotorDriver_FeedbackCoastPulse(); feedback_last_end_ms = now; feedback_pulse_seen = false; }
      return;
    }
    if (feedback_decision.mask == 0U ||
        MotorDriver_GetFeedbackPulseCount() >=
            (g_body_feedback.mode == BODY_PD_VERIFY ? 1U : BODY_PD_MAX_PULSES) ||
        (MotorDriver_GetFeedbackPulseCount() > 0U &&
         (uint32_t)(now - feedback_last_end_ms) < BODY_PD_COAST_MS)) { return; }
    elapsed = now - feedback_trial_start_ms;
    if (elapsed >= g_body_feedback.run_ms) { return; }
    remaining = g_body_feedback.run_ms - elapsed;
    pulse_ms = feedback_decision.pulse_ms < remaining ? feedback_decision.pulse_ms : remaining;
    if (pulse_ms < BODY_PD_MIN_PULSE_MS ||
        pulse_ms > BODY_PD_MAX_ON_MS - MotorDriver_GetFeedbackOnBudgetMs()) { return; }
    if (!MotorDriver_StartFeedbackPulseMask(feedback_decision.mask, feedback_decision.signed_duty, pulse_ms))
    { Diag_Abort(FAULT_NONE, "feedback: pulse/budget/coast gate rejected"); return; }
    feedback_pulse_seen = true;
    g_commissioning.drive_mask = feedback_decision.mask;
    g_commissioning.requested_duty = feedback_decision.signed_duty;
    g_commissioning.pulse_ms = pulse_ms;
    g_commissioning.step = MotorDriver_GetFeedbackPulseCount();
    if (feedback_first_mask == 0U) {
      feedback_first_mask = feedback_decision.mask;
      feedback_first_duty = feedback_decision.signed_duty;
    }
    DebugLog_Printf("#FEEDBACK,pulse,run=%lu,mask=%u,requested_permille=%ld,pulse_ms=%lu,pulses=%lu,on_budget_ms=%lu\r\n",
        (unsigned long)g_commissioning.run_id, feedback_decision.mask,
        (long)Diag_Int(feedback_decision.signed_duty*1000.0f), (unsigned long)pulse_ms,
        (unsigned long)MotorDriver_GetFeedbackPulseCount(), (unsigned long)MotorDriver_GetFeedbackOnBudgetMs());
  }
  else if (g_commissioning.phase == DIAG_FEEDBACK_POST && elapsed >= MOTOR_RESPONSE_POST_MS)
  {
    bool improved;
    g_body_feedback.error_norm_after = Diag_FeedbackErrorNorm();
    improved = feedback_first_mask != 0U && MotorDriver_GetFeedbackPulseCount() > 0U &&
        g_body_feedback.error_norm_after + 0.02f < g_body_feedback.error_norm_before &&
        fabsf(g_body_feedback.rate_dps[0]) < BODY_PD_RATE_DEADBAND_DPS &&
        fabsf(g_body_feedback.rate_dps[1]) < BODY_PD_RATE_DEADBAND_DPS;
    if (g_body_feedback.mode == BODY_PD_VERIFY) {
      g_body_feedback.direction_checked = improved ? 1U : 0U;
      g_body_feedback.p_checked = 0U;
    }
    else if (g_body_feedback.mode == BODY_PD_P) { g_body_feedback.p_checked = improved ? 1U : 0U; }
    MotorDriver_DisableAll();
    g_commissioning.phase = DIAG_COMPLETE;
    DebugLog_Printf("#FEEDBACK,complete,run=%lu,mode=%lu,before_mdeg=%ld,after_mdeg=%ld,improved=%u,first_mask=%lu,first_permille=%ld,direction_checked=%lu,p_checked=%lu,outputs_off=1,not_stability_validation\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)g_body_feedback.mode,
        (long)Diag_Int(g_body_feedback.error_norm_before*1000.0f),
        (long)Diag_Int(g_body_feedback.error_norm_after*1000.0f), improved ? 1U : 0U,
        (unsigned long)feedback_first_mask, (long)Diag_Int(feedback_first_duty*1000.0f),
        (unsigned long)g_body_feedback.direction_checked, (unsigned long)g_body_feedback.p_checked);
    Diag_Event("feedback_complete");
  }
}

static void Diag_ResponseTask(uint32_t now)
{
  uint32_t elapsed;
  /* Once a short pulse has started, sensor/pose changes are observations, not
   * shutdown causes. The IRQ duration cap and hard fault path remain active. */
  if (MotorDriver_ResponseBlockingFaults() != 0U)
  {
    Diag_Abort(FAULT_NONE, "response: blocking hardware/communication fault");
    return;
  }
  now = HAL_GetTick();
  elapsed = now - phase_start_ms;
  if ((g_commissioning.phase == DIAG_RESPONSE_WAIT) &&
      (elapsed >= MOTOR_RESPONSE_PRE_MS))
  {
    /* Check acquisition readiness once more before applying a new pulse. */
    if (!Diag_ResponseReady())
    {
      Diag_Abort(FAULT_NONE, "response: IMUs not ready before pulse start");
      return;
    }
    phase_start_ms = HAL_GetTick();
    g_commissioning.deadline_ms = phase_start_ms + g_commissioning.pulse_ms;
    g_commissioning.deadline_fired = 0U;
    g_commissioning.phase = DIAG_RESPONSE_DRIVE;
    if (!MotorDriver_StartResponsePulseMask((uint8_t)g_commissioning.drive_mask,
                                           g_commissioning.requested_duty,
                                           g_commissioning.pulse_ms))
    {
      Diag_Abort(FAULT_NONE, "response: one/two-motor lease rejected");
      return;
    }
    Diag_Event("response_drive");
  }
  else if (g_commissioning.phase == DIAG_RESPONSE_DRIVE)
  {
    if (g_commissioning.deadline_fired || elapsed >= g_commissioning.pulse_ms)
    {
      MotorDriver_DisableAll();
      pulse_elapsed_ms = elapsed;
      g_commissioning.phase = DIAG_RESPONSE_SETTLE;
      phase_start_ms = now;
      Diag_Event("response_coast");
      DebugLog_Printf("#RESPONSE,run=%lu,elapsed_foreground_ms=%lu,deadline_hit=%lu,encoder=UNTRUSTED_REPORT_ONLY\r\n",
          (unsigned long)g_commissioning.run_id, (unsigned long)elapsed,
          (unsigned long)g_commissioning.deadline_fired);
    }
    else if (!MotorDriver_IsResponsePulseActive())
    {
      Diag_Abort(FAULT_NONE, "response: output lease revoked; no automatic restart");
    }
  }
  else if ((g_commissioning.phase == DIAG_RESPONSE_SETTLE) &&
           (elapsed >= MOTOR_RESPONSE_POST_MS))
  {
    MotorDriver_DisableAll();
    g_commissioning.phase = DIAG_COMPLETE;
    Diag_Event("response_complete");
  }
}

static bool Diag_ReadyToMove(uint32_t now)
{
  const Mpu6050Sample *chassis = MPU6050_GetLatest();
  UnoControlCommand seat = { 0 };
  uint32_t index;
  if (IMU_PD_SHADOW_MODE != 0) { return false; }
  if (!actuators_available || !imu_available || Fault_HasCritical() ||
      (chassis == NULL) || !chassis->valid) { return false; }
  (void)UNO_UART_GetControlCommand(&seat);
  now = HAL_GetTick();
  if ((now - chassis->timestamp_ms) > IMU_DATA_TIMEOUT_MS) { return false; }
  if (seat.valid && seat.active_enabled) { return false; }
  if (COMMISSIONING_REQUIRE_SEAT_IMU &&
      (!seat.valid || !seat.seat_imu_valid ||
       ((now - seat.received_tick_ms) > ACTIVE_IMU_TIMEOUT_MS) ||
       ((Fault_GetFlags() & FAULT_UART2_ERROR) != 0U))) { return false; }
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    EncoderHardwareSnapshot hardware;
    uint8_t expected_af = index == MOTOR_FL ? 1U : 2U;
    (void)Encoder_ReadHardwareSnapshot((MotorId)index, &hardware);
    if (((hardware.cr1 & TIM_CR1_CEN) == 0U) ||
        ((hardware.smcr & TIM_SMCR_SMS) != 3U) ||
        ((hardware.ccer & (TIM_CCER_CC1E | TIM_CCER_CC2E)) !=
                         (TIM_CCER_CC1E | TIM_CCER_CC2E)) ||
        (hardware.a_mode != 2U) || (hardware.b_mode != 2U) ||
        (hardware.a_af != expected_af) || (hardware.b_af != expected_af))
    {
      return false;
    }
  }
  return true;
}

static void Diag_NewRun(const char *label, CommissioningPhase phase)
{
  uint32_t index;
  MotorDriver_DisableAll();
  ++g_commissioning.run_id;
  response_permit = false;
  response_run = false;
  feedback_run = false;
  web_run = false;
  feedback_permit = false;
  (void)Diag_SetLabel(label);
  g_commissioning.phase = phase;
  g_commissioning.step = 1U;
  g_commissioning.stored_records = 0U;
  g_commissioning.overwritten_records = 0U;
  g_commissioning.trace_skipped = 0U;
  g_commissioning.max_loop_interval_us = 0U;
  g_commissioning.deadline_fired = 0U;
  record_head = 0U;
  record_index = 0U;
  dump_active = false;
  record_frozen = false;
  phase_start_ms = HAL_GetTick();
  last_capture_ms = phase_start_ms - COMMISSIONING_CAPTURE_PERIOD_MS;
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    previous_count[index] = Encoder_GetRelativeCount((MotorId)index);
    g_commissioning.quiet_travel[index] = 0U;
    g_commissioning.pulse_travel[index] = 0U;
    g_commissioning.peak_cps[index] = 0;
  }
  Diag_Event("begin");
}

static void Diag_BeginDrive(void)
{
  uint32_t index;
  MotorDriver_DisableAll();
  g_commissioning.deadline_fired = 0U;
  phase_start_ms = HAL_GetTick();
  g_commissioning.deadline_ms = phase_start_ms + g_commissioning.pulse_ms;
  g_commissioning.phase = DIAG_DRIVE;
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    drive_start[index] = Encoder_GetRelativeCount((MotorId)index);
    previous_count[index] = drive_start[index];
    g_commissioning.pulse_travel[index] = 0U;
    g_commissioning.peak_cps[index] = 0;
    if ((g_commissioning.drive_mask & (1U << index)) != 0U)
    {
      if (!MotorDriver_Enable((MotorId)index) || g_commissioning.deadline_fired ||
          !MotorDriver_SetDuty((MotorId)index, g_commissioning.requested_duty))
      {
        Diag_Abort(FAULT_INVALID_MOTOR_COMMAND, "could not enable requested motor set");
        return;
      }
    }
  }
  MotorDriver_Update();
  Diag_Event("drive");
}

static void Diag_PrintSummary(void)
{
  uint32_t index;
  if (web_run) {
    DebugLog_Printf("#WEBPD,stopped,run=%lu,control_updates=%lu,reason=%lu\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)g_body_web.control_updates,
        (unsigned long)g_body_web.stop_reason);
    return;
  }
  if (feedback_run) {
    DebugLog_Printf("#FEEDBACK,stopped,run=%lu,pulses=%lu,on_budget_ms=%lu,reason=%u\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)MotorDriver_GetFeedbackPulseCount(),
        (unsigned long)MotorDriver_GetFeedbackOnBudgetMs(), (unsigned)MotorDriver_GetFeedbackStopReason());
    return;
  }
  if (response_run)
  {
    DebugLog_Printf("#RESPONSE,run=%lu,elapsed_foreground_ms=%lu,encoder=UNTRUSTED_REPORT_ONLY\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)pulse_elapsed_ms);
    return; /* No stale drive_start / fake encoder speed or travel summary. */
  }
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    char count[22];
    Diag_CountText(Encoder_GetRelativeCount((MotorId)index) - drive_start[index], count);
    DebugLog_Printf("#STEP,run=%lu,step=%lu,motor=%s,delta=%s,travel=%lu,peak_cps=%ld,elapsed_ms=%lu\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)g_commissioning.step,
        names[index], count, (unsigned long)g_commissioning.pulse_travel[index],
        (long)g_commissioning.peak_cps[index], (unsigned long)pulse_elapsed_ms);
  }
}

static void Diag_ProbeTask(void)
{
  while ((probe_next < MOTOR_COUNT) && ((probe_mask & (1U << probe_next)) == 0U))
  {
    ++probe_next;
  }
  if (probe_next < MOTOR_COUNT)
  {
    EncoderHardwareSnapshot hardware;
    EncoderInputProbe probe;
    MotorId id = (MotorId)probe_next;
    (void)Encoder_ReadHardwareSnapshot(id, &hardware);
    if (!Encoder_ProbeInputs(id, &probe))
    {
      Diag_Abort(FAULT_NONE, "encoder probe rejected");
      return;
    }
    g_commissioning.encoder_hardware[id] = hardware;
    g_commissioning.encoder_probe[id] = probe;
    DebugLog_Printf("#REG,%s,TIM%lu,CNT=%lu,ARR=%lu,PSC=%lu,CR1=0x%lX,SMCR=0x%lX,CCMR1=0x%lX,CCER=0x%lX,mode=%u/%u,af=%u/%u,pull=%u/%u,AB=%u\r\n",
        names[id], (unsigned long)hardware.timer_number, (unsigned long)hardware.cnt,
        (unsigned long)hardware.arr, (unsigned long)hardware.psc,
        (unsigned long)hardware.cr1, (unsigned long)hardware.smcr,
        (unsigned long)hardware.ccmr1, (unsigned long)hardware.ccer,
        hardware.a_mode, hardware.b_mode, hardware.a_af, hardware.b_af,
        hardware.a_pull, hardware.b_pull, hardware.ab);
    DebugLog_Printf("#PROBE,%s,samples=%lu,cycles=%lu,clock=%lu,max_gap_cycles=%lu,A_edges=%lu,B_edges=%lu,skipped_or_invalid=%lu,sampled_net=%ld,timer_delta=%ld,raw=%lu/%lu,dwt=%u\r\n",
        names[id], (unsigned long)probe.samples, (unsigned long)probe.elapsed_cycles,
        (unsigned long)probe.system_core_clock, (unsigned long)probe.max_gap_cycles,
        (unsigned long)probe.a_edges, (unsigned long)probe.b_edges,
        (unsigned long)probe.invalid_transitions, (long)probe.sampled_net,
        (long)probe.timer_delta, (unsigned long)probe.raw_start,
        (unsigned long)probe.raw_end, probe.cycle_counter_available ? 1U : 0U);
    ++probe_next;
  }
  else
  {
    g_commissioning.phase = DIAG_COMPLETE;
    Diag_Event("probe_complete");
  }
}

static const char *Diag_WebStopName(uint32_t reason)
{
  static const char * const labels[] = {
    "NONE", "WEB_OFF", "COMMAND_TIMEOUT", "INPUT_OR_OWNER", "TILT_RATE_LIMIT",
    "INVALID_OUTPUT", "DRIVE_BUDGET", "EXTERNAL_STOP", "CALIBRATION_FAILED",
    "BODY_ERROR_GROWING", "BODY_ERROR_NOT_REDUCING", "CORRECTION_LIMIT"
  };
  return reason < sizeof(labels)/sizeof(labels[0]) ? labels[reason] : "UNKNOWN";
}

#if BODY_WEB_PD_MODE != 0
static void Diag_WebStop(uint32_t reason, FaultFlag fault)
{
  if (reason != BODY_WEB_STOP_OFF) { off_cycle_inhibit = true; }
  g_body_web.enabled = 0U;
  g_body_web.blocked = reason == 1U ? 0U : 1U;
  g_body_web.stop_reason = reason;
  web_allow_start = false;
  auto_requested = web_remote_requested = false;
  web_feedback_pending = false;
  g_body_web.error_growth_pending = g_body_web.error_growth_elapsed_ms = 0U;
  MotorDriver_DisableAll();
  if (fault != FAULT_NONE) { Fault_Set(fault); }
  (void)Control_SetMode(CONTROL_MODE_MANUAL);
  g_commissioning.phase = reason == 1U ? DIAG_COMPLETE : DIAG_ABORTED;
  DebugLog_Printf("#WEBPD,off,run=%lu,reason=%lu,reason_name=%s,control_updates=%lu,outputs_off=1,requires_fresh_OFF_then_ON=1\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned long)reason,
      Diag_WebStopName(reason),
      (unsigned long)g_body_web.control_updates);
}

static void Diag_WebResponseStop(uint32_t reason, uint32_t held_ms)
{
  /* Revoke output first. These are IMU criteria, not proof that the motor
   * caused the worsening; an external lift can also produce these angles. */
  Diag_WebStop(reason, FAULT_NONE);
  DebugLog_Printf("#WEBPD,response_stop,run=%lu,reason_name=%s,basis=%s,angle_mdeg=%ld,before_angle_mdeg=%ld,rate_roll_mdps=%ld,rate_pitch_mdps=%ld,growth_threshold_mdeg=%ld,growth_hold_ms=%lu,observed_hold_ms=%lu,episode_pulses=%lu,outputs_off=1,cause_not_identified=1\r\n",
      (unsigned long)g_commissioning.run_id, Diag_WebStopName(reason),
      reason == BODY_WEB_STOP_ERROR_GROWING ? "ANGLE_ONLY_PERSISTENT" :
      reason == BODY_WEB_STOP_NO_RESPONSE ? "ANGLE_OR_RATE_RESPONSE" : "EPISODE_LIMIT",
      (long)Diag_Int(g_body_web.response_angle_deg*1000.0f),
      (long)Diag_Int(g_body_web.before_pulse_angle_deg*1000.0f),
      (long)Diag_Int(g_body_web.rate_dps[0]*1000.0f),
      (long)Diag_Int(g_body_web.rate_dps[1]*1000.0f),
      (long)Diag_Int(BODY_WEB_ERROR_GROWTH_DEG*1000.0f),
      (unsigned long)BODY_WEB_ERROR_GROWTH_HOLD_MS, (unsigned long)held_ms,
      (unsigned long)web_episode_pulses);
}

static void Diag_WebCommandTimeout(const UnoControlCommand *command, uint32_t now,
    const char *stage)
{
  uint32_t age = now-command->received_tick_ms;
  const char *cause = !command->valid ? "INVALID_COMMAND" :
      age > ACTIVE_COMMAND_TIMEOUT_MS ? "STALE_FRAME" :
      command->autonomy_protocol && !command->active_override_valid ? "OVERRIDE_LOST" :
      !command->active_enabled ? "ACTIVE_FLAG_LOST" : "UNKNOWN";
  /* Stop before formatting; age/flags describe the snapshot that failed,
   * not a later frame that happened to restore the link. */
  Diag_WebStop(2U, FAULT_COMMAND_TIMEOUT);
  DebugLog_Printf("#WEBPD,command_timeout,stage=%s,cause=%s,t_ms=%lu,rx_ms=%lu,age_ms=%lu,limit_ms=%lu,seq=%lu,valid=%u,autonomy=%u,override=%u,active=%u,rx_count=%lu,crc_errors=%lu,outputs_off=1\r\n",
      stage, cause, (unsigned long)now, (unsigned long)command->received_tick_ms,
      (unsigned long)age, (unsigned long)ACTIVE_COMMAND_TIMEOUT_MS,
      (unsigned long)command->sequence, command->valid ? 1U : 0U,
      command->autonomy_protocol ? 1U : 0U, command->active_override_valid ? 1U : 0U,
      command->active_enabled ? 1U : 0U,
      (unsigned long)UNO_UART_GetReceivedControlCount(),
      (unsigned long)UNO_UART_GetRxCrcErrorCount());
}

static bool Diag_WebAcceptOff(const UnoControlCommand *command)
{
  bool accepted, recovered = false;
  uint32_t flags, now, irq_state = __get_PRIMASK();
  /* Fault_Clear is a read/modify/write: protect other IRQ-latched faults.
   * Recheck freshness after OFF processing, never clear on held ON/AUTO. */
  __disable_irq();
  now = HAL_GetTick();
  accepted = command->valid && !command->active_enabled &&
      (!command->autonomy_protocol || command->active_override_valid) &&
      (uint32_t)(now-command->received_tick_ms) <= ACTIVE_COMMAND_TIMEOUT_MS &&
      MotorDriver_AreAllDisabled();
  if (accepted && (Fault_GetFlags() & FAULT_COMMAND_TIMEOUT) != 0U) {
    Fault_Clear(FAULT_COMMAND_TIMEOUT);
    recovered = true;
  }
  flags = Fault_GetFlags();
  __set_PRIMASK(irq_state);
  if (recovered) {
    DebugLog_Printf("#WEBPD,timeout_recovered,seq=%lu,age_ms=%lu,remaining_faults=0x%08lX,outputs_off=1,requires_fresh_ON=1\r\n",
        (unsigned long)command->sequence, (unsigned long)(now-command->received_tick_ms),
        (unsigned long)flags);
  }
  return accepted; /* Authority only; no owner, calibration or budget reset. */
}

static uint32_t Diag_WebDriverReason(void)
{
  return MotorDriver_GetWebStopReason() == MOTOR_FEEDBACK_DRIVE_BUDGET ?
      BODY_WEB_STOP_DRIVE_BUDGET : BODY_WEB_STOP_INPUT;
}

static const char *Diag_WebPulseReasonName(MotorWebPulseReason reason)
{
  switch (reason) {
    case MOTOR_WEB_PULSE_START: return "START";
    case MOTOR_WEB_PULSE_DEADLINE: return "DEADLINE";
    case MOTOR_WEB_PULSE_ZERO_DEMAND: return "ZERO_DEMAND";
    case MOTOR_WEB_PULSE_OUTPUT_CHANGE: return "PAIR_OR_DIRECTION_CHANGE";
    case MOTOR_WEB_PULSE_EXTERNAL_STOP: return "EXTERNAL_STOP";
    case MOTOR_WEB_PULSE_STALE: return "STALE_INPUT_OR_FOREGROUND";
    case MOTOR_WEB_PULSE_FAULT: return "BLOCKING_FAULT";
    case MOTOR_WEB_PULSE_DRIVE_BUDGET: return "DRIVE_BUDGET";
    default: return "UNKNOWN";
  }
}

static void Diag_WebOutputDiagnostics(void)
{
  MotorWebPulseDiagnostic record;
  /* Do not format during a live pulse or sacrifice control for UART backlog.
   * Five bounded lines per event; one event per foreground invocation. */
  if (!MotorDriver_AreAllDisabled() || DebugLog_GetFreeByteCount() < 1200U ||
      !MotorDriver_PopWebPulseDiagnostic(&record)) { return; }
  const char *prefix = record.off_cycle ? "#OFFCYCLE" : "#WEBPD";
  DebugLog_Printf("%s,output,diag=1,stage=%s,id=%lu,t_ms=%lu,start_ms=%lu,requested_ms=%lu,elapsed_ms=%lu,mask=%u,duty_permille=%ld,reason=%s,en_latch=%u,en_input=%u,r_ready=%u,l_ready=%u\r\n",
      prefix,
      record.reason == MOTOR_WEB_PULSE_START ? "START" : "END",
      (unsigned long)record.pulse_id, (unsigned long)record.time_ms,
      (unsigned long)record.start_ms, (unsigned long)record.requested_ms,
      (unsigned long)record.elapsed_ms, record.mask, (long)record.duty_permille,
      Diag_WebPulseReasonName(record.reason), record.en_latch_mask, record.en_input_mask,
      record.rpwm_ready_mask, record.lpwm_ready_mask);
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    DebugLog_Printf("%s,pwm,diag=1,stage=%s,id=%lu,motor=%u,r_ccr=%lu,l_ccr=%lu,r_arr=%lu,l_arr=%lu\r\n",
        prefix,
        record.reason == MOTOR_WEB_PULSE_START ? "START" : "END",
        (unsigned long)record.pulse_id, i,
        (unsigned long)record.rpwm_compare[i], (unsigned long)record.lpwm_compare[i],
        (unsigned long)record.rpwm_arr[i], (unsigned long)record.lpwm_arr[i]);
  }
}

static void Diag_WebExposureSnapshot(void)
{
  g_body_web.pulses = MotorDriver_GetWebPulseCount();
  g_body_web.window_on_ms = MotorDriver_GetWebWindowOnMs();
  g_body_web.window_starts = MotorDriver_GetWebWindowStarts();
  g_body_web.rest_ms = MotorDriver_GetWebRestRemainingMs();
}

#endif

static void Diag_WebTask(void)
{
#if BODY_WEB_PD_MODE != 0
  UnoControlCommand command = {0};
  float pose[2], target[2], rate[2];
  uint32_t now, sample_ms;
  bool command_fresh, explicit_override;
  Diag_WebExposureSnapshot();
  (void)UNO_UART_GetControlCommand(&command);
  now = HAL_GetTick();
  command_fresh = command.valid && (uint32_t)(now-command.received_tick_ms) <= ACTIVE_COMMAND_TIMEOUT_MS;
  explicit_override = command.valid && (!command.autonomy_protocol || command.active_override_valid);
  if (command_fresh && explicit_override && !command.active_enabled) {
    if (Commissioning_IsWebActive()) { Diag_WebStop(1U, FAULT_NONE); }
    auto_requested = web_remote_requested = false;
    /* The dedicated OFF owner already admitted an explicit OFF. Do not lose
     * ON authority merely because one of its single-motor pulses is live. */
    web_allow_start = Commissioning_IsOffCycleActive() || Diag_WebAcceptOff(&command);
    if (web_allow_start) { g_body_web.blocked = 0U; }
  } else if (command_fresh && explicit_override && command.active_enabled &&
      (Commissioning_IsWebActive() || web_allow_start || auto_requested)) {
    web_remote_requested = true;
    auto_requested = web_allow_start = false;
  }
  if (web_remote_requested && (!command_fresh || !explicit_override || !command.active_enabled)) {
    Diag_WebCommandTimeout(&command, now, "ENTRY");
    return;
  }
  /* One body-only calibration attempt per boot. Neither WiFi nor seat packets
   * are a prerequisite; no motor is enabled while collecting the reference. */
  if (auto_cal_pending) {
    if (g_imu_shadow.state == IMU_SHADOW_READY) { auto_cal_pending = false; }
    else if (g_imu_shadow.state == IMU_SHADOW_FAILED) {
      auto_cal_pending = false;
      Diag_WebStop(8U, FAULT_NONE);
      DebugLog_Printf("#AUTO,calibration_failed,flags=%lu,outputs_off=1,restart_or_recalibrate_required=1\r\n",
          (unsigned long)g_imu_shadow.flags);
      return;
    } else {
      if (g_imu_shadow.state == IMU_SHADOW_UNCALIBRATED && actuators_available && imu_available &&
          !Commissioning_IsBusy() && !dump_active && MotorDriver_AreAllDisabled() &&
          ImuShadow_BeginBodyCalibration(now)) {
        DebugLog_Write("#AUTO,body_calibration_started,stationary_ms=5000,outputs_off=1,seat_required=0\r\n");
      }
      return;
    }
  }
  if (!Commissioning_IsWebActive()) {
    if (!auto_requested && !web_remote_requested) { return; }
    /* A commanded ON can wait for a valid calibration, but never re-zero it. */
    if (g_imu_shadow.state == IMU_SHADOW_UNCALIBRATED ||
        g_imu_shadow.state == IMU_SHADOW_CALIBRATING) { return; }
    if (Commissioning_IsBusy() || dump_active) {
      Commissioning_Stop();
      g_body_web.blocked = 1U; g_body_web.stop_reason = 7U;
      DebugLog_Write("#WEBPD,rejected=diagnostic_busy,outputs_off=1,requires_OFF_then_ON\r\n");
      return;
    }
    if (!Diag_BodyReady(true) || !Diag_BodyReference() ||
        !BodyPd_InitWeb(&web_context, g_body_web.kp, g_body_web.kd) ||
        !Control_SetMode(CONTROL_MODE_IMU_DAMPING)) {
      Diag_WebStop(3U, FAULT_NONE);
      DebugLog_Write("#WEBPD,rejected=calibration_chassis_fault_or_mode,outputs_off=1,requires_OFF_then_ON\r\n");
      return;
    }
    Diag_NewRun("body_runtime", DIAG_WEB_BODY_PD);
    web_run = true;
    web_last_sample_ms = 0U;
    g_body_web.calibration_id = g_imu_shadow.calibration_id;
    g_body_web.enabled = 1U; g_body_web.blocked = 0U; g_body_web.stop_reason = 0U;
    g_body_web.control_updates = 0U;
    g_commissioning.drive_mask = 0U; g_commissioning.requested_duty = 0.0f;
    if (!MotorDriver_BeginWebControl(g_imu_shadow.pose_time_ms[0], command.received_tick_ms, web_remote_requested))
    { Diag_WebStop(5U, FAULT_INVALID_CONTROL_OUTPUT); return; }
    web_feedback_pending = web_quiet_pending = false;
    g_body_web.error_growth_pending = g_body_web.error_growth_elapsed_ms = 0U;
    web_episode_pulses = 0U;
    DebugLog_Printf("#WEBPD,on,run=%lu,cal_id=%lu,kp_milli=%ld,kd_milli=%ld,max_percent=40,control=PULSE_GUARDED,min_pulse_ms=%lu,max_pulse_ms=%lu,rest_ms=%lu,window_ms=%lu,max_starts=%lu,max_on_ms=%lu,body_only=1,heave=OFF,source=%s\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)g_body_web.calibration_id,
        (long)Diag_Int(g_body_web.kp*1000.0f), (long)Diag_Int(g_body_web.kd*1000.0f),
        (unsigned long)BODY_WEB_MIN_PULSE_MS,
        (unsigned long)BODY_WEB_MAX_PULSE_MS, (unsigned long)BODY_WEB_COAST_MS,
        (unsigned long)BODY_WEB_BUDGET_WINDOW_MS,
        (unsigned long)BODY_WEB_MAX_STARTS_IN_WINDOW,
        (unsigned long)BODY_WEB_MAX_ON_IN_WINDOW_MS,
        web_remote_requested ? "WEB" : "AUTO");
  }
  /* Re-read after acquiring the owner: an OFF RX IRQ during startup must
   * never be followed by PWM from an older ON snapshot. Later OFF RX IRQs
   * revoke the driver owner directly, including during enable preparation. */
  (void)UNO_UART_GetControlCommand(&command);
  now = HAL_GetTick();
  explicit_override = command.valid && (!command.autonomy_protocol || command.active_override_valid);
  if (explicit_override && !command.active_enabled) { Diag_WebStop(1U, FAULT_NONE); return; }
  if (web_remote_requested && (!command.valid || !explicit_override ||
      (uint32_t)(now-command.received_tick_ms) > ACTIVE_COMMAND_TIMEOUT_MS))
  { Diag_WebCommandTimeout(&command, now, "OWNER_RECHECK"); return; }
  if (!Diag_BodyReady(true) || g_body_web.calibration_id != g_imu_shadow.calibration_id)
  { Diag_WebStop(BODY_WEB_STOP_INPUT, FAULT_INVALID_CONTROL_OUTPUT); return; }
  if (!MotorDriver_WebHeartbeat(g_imu_shadow.pose_time_ms[0], command.received_tick_ms, web_remote_requested))
  { Diag_WebStop(Diag_WebDriverReason(), FAULT_NONE); return; }
  sample_ms = g_imu_shadow.pose_time_ms[0];
  if (web_context.seen && sample_ms == web_last_sample_ms) { return; }
  for (unsigned axis = 0U; axis < 2U; ++axis) {
    pose[axis] = (axis == 0U ? g_imu_shadow.roll_rad[0] : g_imu_shadow.pitch_rad[0])*57.2957795f;
    target[axis] = g_body_feedback.reference_deg[axis]; /* Web never inherits a TTL test offset. */
    rate[axis] = g_imu_shadow.angular_rate_rads[0][axis]*57.2957795f;
    if (!isfinite(pose[axis]) || fabsf(pose[axis]-target[axis]) > BODY_WEB_MAX_TILT_DEG ||
        !isfinite(rate[axis]) || fabsf(rate[axis]) > BODY_WEB_MAX_RATE_DPS)
    { Diag_WebStop(4U, FAULT_INVALID_CONTROL_OUTPUT); return; }
  }
  if (!BodyPd_Step(&web_context, BODY_PD_PD, sample_ms, pose, target, rate, &web_decision))
  { Diag_WebStop(5U, FAULT_INVALID_CONTROL_OUTPUT); return; }
  web_last_sample_ms = sample_ms;
  for (unsigned axis = 0U; axis < 2U; ++axis) {
    g_body_web.error_deg[axis] = web_decision.error_deg[axis];
    g_body_web.rate_dps[axis] = web_decision.rate_dps[axis];
    g_body_web.demand_dps[axis] = web_decision.demand_dps[axis];
  }
  g_body_web.requested_mask = web_decision.mask;
  g_body_web.projected_duty = web_decision.projected_duty;
  g_body_web.requested_pulse_ms = web_decision.pulse_ms;
  /* Rate remains in the D term and the two-pulse no-response metric. It is
   * NOT an angle and cannot by itself trigger BODY_ERROR_GROWING. */
  float angle_error = hypotf(web_decision.error_deg[0], web_decision.error_deg[1]);
  float metric = fmaxf(angle_error,
      0.25f*hypotf(web_decision.rate_dps[0], web_decision.rate_dps[1]));
  g_body_web.response_metric = metric;
  g_body_web.response_angle_deg = angle_error;
  if (g_body_web.control_updates < UINT32_MAX) { ++g_body_web.control_updates; }
  Diag_WebExposureSnapshot();
  if (web_feedback_pending && !MotorDriver_IsWebOutputActive() && g_body_web.rest_ms == 0U) {
    if (web_context.correction_active &&
        angle_error > g_body_web.before_pulse_angle_deg + BODY_WEB_ERROR_GROWTH_DEG) {
      if (!g_body_web.error_growth_pending) {
        web_growth_since_ms = sample_ms;
        g_body_web.error_growth_pending = 1U;
      }
      g_body_web.error_growth_elapsed_ms = sample_ms-web_growth_since_ms;
      if (g_body_web.error_growth_elapsed_ms >= BODY_WEB_ERROR_GROWTH_HOLD_MS)
      { Diag_WebResponseStop(BODY_WEB_STOP_ERROR_GROWING, g_body_web.error_growth_elapsed_ms); }
      /* Heartbeats/sensors continue, but no new dose while angle worsening
       * is being confirmed. Quiet/OFF/faults can still cancel immediately. */
      return;
    }
    g_body_web.error_growth_pending = g_body_web.error_growth_elapsed_ms = 0U;
    web_feedback_pending = false;
    if (web_context.correction_active && web_episode_pulses >= BODY_WEB_NO_RESPONSE_PULSES &&
        web_episode_metric - metric < BODY_WEB_MIN_ERROR_IMPROVEMENT_DEG)
    { Diag_WebResponseStop(BODY_WEB_STOP_NO_RESPONSE, 0U); return; }
    if (web_context.correction_active && web_episode_pulses >= BODY_WEB_MAX_EPISODE_PULSES)
    { Diag_WebResponseStop(BODY_WEB_STOP_EPISODE, 0U); return; }
  }
  if (!web_context.correction_active) {
    if (!web_quiet_pending) { web_quiet_since_ms = sample_ms; web_quiet_pending = true; }
    if ((uint32_t)(sample_ms-web_quiet_since_ms) >= BODY_WEB_QUIET_RESET_MS) {
      web_episode_pulses = 0U; /* Driver's rolling exposure NEVER resets here. */
    }
  } else { web_quiet_pending = false; }
  uint32_t before_count = MotorDriver_GetWebPulseCount();
  if (!MotorDriver_ApplyWebOutput(web_decision.mask, web_decision.signed_duty, web_decision.pulse_ms))
  { Diag_WebStop(MotorDriver_GetWebStopReason() == MOTOR_FEEDBACK_DRIVE_BUDGET ?
      BODY_WEB_STOP_DRIVE_BUDGET : BODY_WEB_STOP_OUTPUT, FAULT_NONE); return; }
  Diag_WebExposureSnapshot();
  if (g_body_web.pulses != before_count) {
    if (web_episode_pulses == 0U) { web_episode_metric = metric; }
    ++web_episode_pulses; web_feedback_pending = true;
    g_body_web.before_pulse_angle_deg = angle_error;
    g_body_web.error_growth_pending = g_body_web.error_growth_elapsed_ms = 0U;
    DebugLog_Printf("#WEBPD,pulse,run=%lu,t_ms=%lu,mask=%u,requested_permille=%ld,pulse_ms=%lu,pulses=%lu,window_starts=%lu,on_budget_ms=%lu,control=PULSE_GUARDED\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)HAL_GetTick(), web_decision.mask,
        (long)Diag_Int(web_decision.signed_duty*1000.0f), (unsigned long)web_decision.pulse_ms,
        (unsigned long)g_body_web.pulses, (unsigned long)g_body_web.window_starts,
        (unsigned long)g_body_web.window_on_ms);
  }
  g_commissioning.drive_mask = web_decision.mask;
  g_commissioning.requested_duty = web_decision.signed_duty;
  g_commissioning.pulse_ms = web_decision.pulse_ms; /* Request, not actual exposure. */
#endif
}

#if (MOTOR_OFF_CYCLE_MODE != 0) && (BODY_WEB_PD_MODE != 0)
static void Diag_OffCycleCommandSnapshot(const UnoControlCommand *command, uint32_t now)
{
  g_off_cycle.command_age_ms = command->valid ? now-command->received_tick_ms : UINT32_MAX;
  /* Bit 0 valid, bit 1 modern protocol, bit 2 explicit override, bit 3 ON. */
  g_off_cycle.command_flags = (command->valid ? 1U : 0U) | (command->autonomy_protocol ? 2U : 0U) |
      (command->active_override_valid ? 4U : 0U) | (command->active_enabled ? 8U : 0U);
}

static void Diag_OffCycleStop(OffCycleStop reason, const char *cause)
{
  bool handoff = reason == OFF_CYCLE_STOP_ON;
  MotorFeedbackStop driver_reason = MotorDriver_GetOffCycleStopReason();
  g_off_cycle.enabled = 0U;
  g_off_cycle.blocked = handoff ? 0U : 1U;
  g_off_cycle.stop_reason = reason;
  g_off_cycle.paused = g_off_cycle.recovery_ms = 0U;
  if (!handoff) { off_cycle_inhibit = true; }
  off_cycle_pulse_seen = false;
  MotorDriver_DisableAll(); /* Output OFF before UART formatting. */
  g_commissioning.drive_mask = 0U; g_commissioning.requested_duty = 0.0f;
  g_commissioning.phase = handoff ? DIAG_COMPLETE : DIAG_ABORTED;
  DebugLog_Printf("#OFFCYCLE,stopped,run=%lu,reason=%u,cause=%s,driver_reason=%u,command_age_ms=%lu,command_flags=%lu,fault=0x%08lx,step=%lu,remaining_ms=%lu,pulses=%lu,outputs_off=1,restart_required=%u\r\n",
      (unsigned long)g_commissioning.run_id, (unsigned)reason,
      cause, (unsigned)driver_reason, (unsigned long)g_off_cycle.command_age_ms,
      (unsigned long)g_off_cycle.command_flags, (unsigned long)Fault_GetFlags(),
      (unsigned long)(g_off_cycle.step+1U), (unsigned long)g_off_cycle.remaining_ms,
      (unsigned long)g_off_cycle.pulses, handoff ? 0U : 1U);
}

static bool Diag_OffCycleAnglesWithinBounds(void)
{
  for (unsigned axis = 0U; axis < 2U; ++axis) {
    float pose = (axis == 0U ? g_imu_shadow.roll_rad[0] : g_imu_shadow.pitch_rad[0])*57.2957795f;
    float rate = g_imu_shadow.angular_rate_rads[0][axis]*57.2957795f;
    if (!isfinite(pose) || fabsf(pose-g_body_feedback.reference_deg[axis]) > BODY_WEB_MAX_TILT_DEG ||
        !isfinite(rate) || fabsf(rate) > BODY_WEB_MAX_RATE_DPS) { return false; }
  }
  return true;
}
#endif

static void Diag_OffCycleTask(void)
{
#if (MOTOR_OFF_CYCLE_MODE != 0) && (BODY_WEB_PD_MODE != 0)
  if (off_cycle_inhibit && !Commissioning_IsOffCycleActive()) { return; }
  UnoControlCommand command = {0};
  (void)UNO_UART_GetControlCommand(&command);
  uint32_t now = HAL_GetTick(); /* Never reuse a pre-UART timestamp. */
  bool fresh = command.valid && (uint32_t)(now-command.received_tick_ms) <= ACTIVE_COMMAND_TIMEOUT_MS;
  if (fresh && command.autonomy_protocol && !command.active_override_valid && !command.active_enabled &&
      !Commissioning_IsOffCycleActive()) { off_cycle_boot_default_seen = true; }
  /* Legacy/default OFF has no proof of a human selection, so it cannot arm
   * this MOVING mode. The unchanged modern Arduino emits A7 + override=1. */
  bool off_authorized = command.valid && command.autonomy_protocol && command.active_override_valid && !command.active_enabled;
  bool off_selected = fresh && off_authorized;
  if (Commissioning_IsOffCycleActive()) {
    Diag_OffCycleCommandSnapshot(&command, now);
    if (fresh && command.active_override_valid && command.active_enabled) {
      Diag_OffCycleStop(OFF_CYCLE_STOP_ON, "EXPLICIT_ON");
      web_allow_start = true; /* Explicit OFF was already observed; normal ON PD follows. */
      return;
    }
    /* Only age loss pauses. Loss of authority, reboot/IRQ stop and invalid
     * metadata still latch a stop; no amount of later OFF can re-arm them. */
    if (!off_authorized) {
      Diag_OffCycleStop(OFF_CYCLE_STOP_COMMAND, !command.valid ? "INVALID_COMMAND" :
          !command.autonomy_protocol ? "LEGACY_COMMAND" :
          !command.active_override_valid ? "OVERRIDE_LOST" : "ON_NOT_FRESH");
      return;
    }
    if (!Diag_BodyReady(false) || g_off_cycle.calibration_id != g_imu_shadow.calibration_id) {
      Diag_OffCycleStop(OFF_CYCLE_STOP_INPUT, "BODY_OR_CALIBRATION"); return;
    }
    if (!Diag_OffCycleAnglesWithinBounds()) { Diag_OffCycleStop(OFF_CYCLE_STOP_TILT_RATE, "TILT_OR_RATE"); return; }
    if (!MotorDriver_OffCycleHeartbeat(g_imu_shadow.pose_time_ms[0], command.received_tick_ms)) {
      Diag_OffCycleStop(OFF_CYCLE_STOP_DRIVER, "OWNER_REVOKED"); return;
    }
    if (off_cycle_pulse_seen && !MotorDriver_IsOffCycleOutputActive()) {
      off_cycle_pulse_seen = false;
      uint32_t elapsed = MotorDriver_GetOffCycleLastElapsedMs();
      uint32_t consumed = elapsed < g_off_cycle.remaining_ms ? elapsed : g_off_cycle.remaining_ms;
      g_off_cycle.remaining_ms -= consumed;
      DebugLog_Printf("#OFFCYCLE,pulse_end,run=%lu,step=%lu,elapsed_ms=%lu,remaining_ms=%lu,outputs_off=1,next_wait_ms=%lu,measurement=SOFTWARE_TICKS\r\n",
          (unsigned long)g_commissioning.run_id, (unsigned long)(g_off_cycle.step+1U),
          (unsigned long)elapsed, (unsigned long)g_off_cycle.remaining_ms,
          (unsigned long)MotorDriver_GetOffCycleRestRemainingMs());
      if (g_off_cycle.remaining_ms == 0U) {
        g_off_cycle.step = (g_off_cycle.step+1U) % (2U*MOTOR_COUNT);
        if (g_off_cycle.step == 0U && g_off_cycle.cycles != UINT32_MAX) { ++g_off_cycle.cycles; }
        g_off_cycle.remaining_ms = MOTOR_OFF_CYCLE_PULSE_MS;
      }
      g_commissioning.drive_mask = 0U; g_commissioning.requested_duty = 0.0f;
    }
    if (MotorDriver_IsOffCyclePaused()) {
      if (g_off_cycle.paused == 0U) {
        g_off_cycle.paused = 1U; g_off_cycle.stop_reason = OFF_CYCLE_STOP_COMMAND;
        g_off_cycle.recovery_ms = 0U;
        if (g_off_cycle.pause_count != UINT32_MAX) { ++g_off_cycle.pause_count; }
        DebugLog_Printf("#OFFCYCLE,paused,cause=COMMAND_AGE,trigger_age_ms=%lu,current_command_age_ms=%lu,command_flags=%lu,step=%lu,remaining_ms=%lu,pauses=%lu,outputs_off=1,recovery_required_ms=%lu\r\n",
            (unsigned long)MotorDriver_GetOffCyclePauseCommandAgeMs(),
            (unsigned long)g_off_cycle.command_age_ms, (unsigned long)g_off_cycle.command_flags,
            (unsigned long)(g_off_cycle.step+1U), (unsigned long)g_off_cycle.remaining_ms,
            (unsigned long)g_off_cycle.pause_count, (unsigned long)MOTOR_OFF_CYCLE_RECOVERY_MS);
      }
      if (!fresh) { g_off_cycle.recovery_ms = 0U; return; }
      g_off_cycle.recovery_ms = MotorDriver_GetOffCycleRecoveryMs();
      if (g_off_cycle.recovery_ms < MOTOR_OFF_CYCLE_RECOVERY_MS ||
          MotorDriver_GetOffCycleRestRemainingMs() != 0U) { return; }
      if (!MotorDriver_ResumeOffCycle()) {
        if (MotorDriver_IsOffCyclePaused()) { return; } /* A new age gap can race the admission check. */
        Diag_OffCycleStop(OFF_CYCLE_STOP_DRIVER, "RESUME_REJECTED"); return;
      }
      g_off_cycle.paused = 0U; g_off_cycle.stop_reason = OFF_CYCLE_STOP_NONE;
      DebugLog_Printf("#OFFCYCLE,resumed,step=%lu,remaining_ms=%lu,recovery_ms=%lu,outputs_off=1,remaining_dose_only=1\r\n",
          (unsigned long)(g_off_cycle.step+1U), (unsigned long)g_off_cycle.remaining_ms,
          (unsigned long)g_off_cycle.recovery_ms);
      return; /* Re-read authority before any resumed PWM, never drive on admission. */
    }
    if (off_cycle_pulse_seen || MotorDriver_GetOffCycleRestRemainingMs() != 0U) { return; }
    MotorId id = (MotorId)(g_off_cycle.step/2U);
    bool positive = (g_off_cycle.step % 2U) == 0U;
    if (!MotorDriver_StartOffCyclePulseMs(id, positive, g_off_cycle.remaining_ms)) {
      if (MotorDriver_IsOffCyclePaused()) { return; } /* Timeout during EN settle: remain OFF, no consumed dose. */
      Diag_OffCycleStop(OFF_CYCLE_STOP_DRIVER, "PULSE_REJECTED"); return;
    }
    off_cycle_pulse_seen = true;
    g_off_cycle.pulses = MotorDriver_GetOffCyclePulseCount();
    g_commissioning.step = g_off_cycle.step+1U;
    g_commissioning.drive_mask = (uint32_t)(1U << (unsigned)id);
    g_commissioning.requested_duty = positive ? MOTOR_OFF_CYCLE_DUTY : -MOTOR_OFF_CYCLE_DUTY;
    g_commissioning.pulse_ms = g_off_cycle.remaining_ms;
    DebugLog_Printf("#OFFCYCLE,pulse_start,run=%lu,t_ms=%lu,step=%lu,motor=%s,direction=%s,duty_permille=%ld,requested_ms=%lu,pulses=%lu\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned long)HAL_GetTick(),
        (unsigned long)(g_off_cycle.step+1U), names[id], positive ? "CCW" : "CW",
        (long)Diag_Int(g_commissioning.requested_duty*1000.0f),
        (unsigned long)g_off_cycle.remaining_ms, (unsigned long)g_off_cycle.pulses);
    return;
  }
  if (!off_cycle_boot_default_seen || !off_selected || auto_cal_pending || Commissioning_IsWebActive() ||
      Commissioning_IsBusy() || dump_active || !MotorDriver_AreAllDisabled() ||
      !Diag_BodyReady(false) || !Diag_BodyReference()) { return; }
  if (!Diag_OffCycleAnglesWithinBounds()) { return; }
  if (!Control_SetMode(CONTROL_MODE_MANUAL)) { return; }
  Diag_NewRun("off_cycle", DIAG_OFF_CYCLE);
  g_off_cycle = (OffCycleSnapshot){0};
  g_off_cycle.calibration_id = g_imu_shadow.calibration_id;
  g_off_cycle.remaining_ms = MOTOR_OFF_CYCLE_PULSE_MS;
  Diag_OffCycleCommandSnapshot(&command, now);
  if (!MotorDriver_BeginOffCycle(g_imu_shadow.pose_time_ms[0], command.received_tick_ms)) {
    Diag_OffCycleStop(OFF_CYCLE_STOP_DRIVER, "ADMISSION_REJECTED"); return;
  }
  g_off_cycle.enabled = 1U;
  off_cycle_pulse_seen = false;
  DebugLog_Printf("#OFFCYCLE,started,run=%lu,sequence=FL_CCW/FL_CW/FR_CCW/FR_CW/RL_CCW/RL_CW/RR_CCW/RR_CW,repeat=1,source=EXPLICIT_WEB_OFF,web_OFF_IS_NOT_STOP=1\r\n",
      (unsigned long)g_commissioning.run_id);
  /* No PWM on entry: initial OFF interval plus next-task command recheck.
   * A valid ON received during owner acquisition cannot cause a stale OFF pulse. */
#endif
}

static void Diag_OffCycleStatus(void)
{
  DebugLog_Printf("#OFFCYCLE,status,available=%u,enabled=%lu,blocked=%lu,inhibited_until_restart=%u,boot_default_seen=%u,reason=%lu,step=%lu,cycles=%lu,pulses=%lu,owner=%u,output=%u,rest_ms=%lu,web_OFF_IS_NOT_STOP=1\r\n",
      MOTOR_OFF_CYCLE_MODE != 0 && BODY_WEB_PD_MODE != 0,
      (unsigned long)g_off_cycle.enabled, (unsigned long)g_off_cycle.blocked,
      off_cycle_inhibit, off_cycle_boot_default_seen, (unsigned long)g_off_cycle.stop_reason,
      (unsigned long)(g_off_cycle.step+1U), (unsigned long)g_off_cycle.cycles,
      (unsigned long)g_off_cycle.pulses, MotorDriver_IsOffCycleActive(),
      MotorDriver_IsOffCycleOutputActive(), (unsigned long)MotorDriver_GetOffCycleRestRemainingMs());
  DebugLog_Printf("#OFFCYCLE,link,paused=%lu,remaining_ms=%lu,pauses=%lu,command_age_ms=%lu,command_flags=%lu,recovery_ms=%lu,last_trigger_age_ms=%lu,flags_bits=VALID/MODERN/OVERRIDE/ON\r\n",
      (unsigned long)g_off_cycle.paused, (unsigned long)g_off_cycle.remaining_ms,
      (unsigned long)g_off_cycle.pause_count, (unsigned long)g_off_cycle.command_age_ms,
      (unsigned long)g_off_cycle.command_flags, (unsigned long)g_off_cycle.recovery_ms,
      (unsigned long)MotorDriver_GetOffCyclePauseCommandAgeMs());
}

/* Keep tuning visible without changing the A/UART/JSON contracts. Print only
 * at boot and explicit status requests, not at the sensor/control rate. */
static void Diag_WebConfiguration(void)
{
  DebugLog_Printf("#WEBPD,config,version=8,revision=%u,start_mdeg=%ld,start_hold_ms=%lu,stop_mdeg=%ld,start_rate_mdps=%ld,rate_hold_ms=%lu,stop_rate_mdps=%ld,rate_tau_ms=%ld,single_spike_rejected=1,min_pulse_ms=%lu,max_pulse_ms=%lu,timeout_recovery=1,error_growth_basis=ANGLE_ONLY,error_growth_hold_ms=%lu,direction_deadband_milli=%ld\r\n",
      BODY_WEB_TUNING_REVISION, (long)Diag_Int(BODY_WEB_START_DEG*1000.0f),
      (unsigned long)BODY_WEB_START_HOLD_MS, (long)Diag_Int(BODY_WEB_STOP_DEG*1000.0f),
      (long)Diag_Int(BODY_WEB_START_RATE_DPS*1000.0f), (unsigned long)BODY_WEB_RATE_HOLD_MS,
      (long)Diag_Int(BODY_WEB_STOP_RATE_DPS*1000.0f), (long)Diag_Int(BODY_WEB_RATE_TAU_S*1000.0f),
      (unsigned long)BODY_WEB_MIN_PULSE_MS, (unsigned long)BODY_WEB_MAX_PULSE_MS,
      (unsigned long)BODY_WEB_ERROR_GROWTH_HOLD_MS,
      (long)Diag_Int(BODY_WEB_DIRECTION_DEADBAND*1000.0f));
  DebugLog_Printf("#WEBPD,diagnostics,version=1,records_lost=%lu,ttl_bytes_lost=%lu,measurement=REGISTERS_SOFTWARE_TICKS,physical_pwm_verified=0\r\n",
      (unsigned long)MotorDriver_GetWebPulseDiagnosticDropCount(),
      (unsigned long)DebugLog_GetDroppedByteCount());
}

void Commissioning_Init(void)
{
  memset((void *)&g_commissioning, 0, sizeof(g_commissioning));
  g_commissioning.version = 8U;
  memset((void *)&g_body_feedback, 0, sizeof(g_body_feedback));
  g_body_feedback.kp = BODY_PD_DEFAULT_KP;
  g_body_feedback.kd = BODY_PD_DEFAULT_KD;
  feedback_permit = feedback_run = false;
  memset((void *)&g_body_web, 0, sizeof(g_body_web));
  g_body_web.kp = BODY_WEB_DEFAULT_KP; g_body_web.kd = BODY_WEB_DEFAULT_KD;
  web_allow_start = web_run = false;
  memset((void *)&g_off_cycle, 0, sizeof(g_off_cycle));
  off_cycle_inhibit = off_cycle_pulse_seen = off_cycle_boot_default_seen = false;
  web_feedback_pending = web_quiet_pending = false;
  web_episode_pulses = web_quiet_since_ms = web_growth_since_ms = 0U;
  web_episode_metric = 0.0f;
  auto_cal_pending = BODY_WEB_AUTO_CALIBRATE != 0 && BODY_WEB_PD_MODE != 0;
  auto_requested = false;
  web_remote_requested = false;
  response_permit = false;
  response_run = false;
  (void)Diag_SetLabel("boot");
  trace_enabled = true;
  dump_active = false;
  six_active = false;
  quiet_only = false;
  record_frozen = false;
  record_head = 0U;
  record_index = 0U;
  last_capture_ms = HAL_GetTick();
  last_trace_ms = last_capture_ms;
  last_shadow_trace_ms = last_capture_ms;
  last_shadow_state = IMU_SHADOW_UNCALIBRATED;
  DebugLog_Printf("#DIAG,firmware=" APP_CONTROL_RELEASE ",web_pulse_diag=1,timeout_recovery=1,boot_outputs=OFF,auto_start=%u,body_calibration_ms=5000,requires_OFF_then_ON=1\r\n", BODY_AUTO_START);
  DebugLog_Printf("#RELEASE,profile=CHASSIS_PD,kp_milli=%ld,kd_milli=%ld,standalone=%u,OFF_cycle=%u,web_OFF_stops=%u,seat_feedback=0,encoder_feedback=0,heave=OFF,physical_control_validated=0\r\n",
      (long)Diag_Int(BODY_WEB_DEFAULT_KP*1000.0f), (long)Diag_Int(BODY_WEB_DEFAULT_KD*1000.0f),
      MOTOR_STANDALONE_CYCLE_MODE, MOTOR_OFF_CYCLE_MODE, MOTOR_OFF_CYCLE_MODE == 0);
  DebugLog_Printf("#WEBPD,enabled=%u,control=PULSE_GUARDED,body_only=1,max_percent=40,min_pulse_ms=%lu,max_pulse_ms=%lu,rest_ms=%lu,window_ms=%lu,max_starts=%lu,max_on_ms=%lu,start_mdeg=%ld,stop_mdeg=%ld,auto_start=%u\r\n",
      BODY_WEB_PD_MODE, (unsigned long)BODY_WEB_MIN_PULSE_MS,
      (unsigned long)BODY_WEB_MAX_PULSE_MS, (unsigned long)BODY_WEB_COAST_MS,
      (unsigned long)BODY_WEB_BUDGET_WINDOW_MS,
      (unsigned long)BODY_WEB_MAX_STARTS_IN_WINDOW,
      (unsigned long)BODY_WEB_MAX_ON_IN_WINDOW_MS,
      (long)Diag_Int(BODY_WEB_START_DEG*1000.0f),
      (long)Diag_Int(BODY_WEB_STOP_DEG*1000.0f), BODY_AUTO_START);
  Diag_WebConfiguration();
  DebugLog_Printf("#OFFCYCLE,config,version=2,enabled=%u,duty_permille=%ld,pulse_ms=%lu,reversal_off_ms=%lu,between_motors_ms=%lu,boot_auto_start=0,UART_timeout_pause=1,recovery_ms=%lu,remaining_dose_only=1,web_loss_distinguishable=0,endstop_verified=0,return_position_verified=0\r\n",
      MOTOR_OFF_CYCLE_MODE != 0 && BODY_WEB_PD_MODE != 0,
      (long)Diag_Int(MOTOR_OFF_CYCLE_DUTY*1000.0f), (unsigned long)MOTOR_OFF_CYCLE_PULSE_MS,
      (unsigned long)MOTOR_OFF_CYCLE_COAST_MS, (unsigned long)MOTOR_OFF_CYCLE_MOTOR_GAP_MS,
      (unsigned long)MOTOR_OFF_CYCLE_RECOVERY_MS);
  DebugLog_Printf("#FEEDBACK,enabled=%u,body_only=1,heave=OFF,auto_start=0,max_run_ms=%lu,max_pulses=%lu,max_on_ms=%lu,max_pulse_ms=%lu\r\n",
      BODY_PD_TEST_MODE, (unsigned long)BODY_PD_MAX_RUN_MS, (unsigned long)BODY_PD_MAX_PULSES,
      (unsigned long)BODY_PD_MAX_ON_MS, (unsigned long)BODY_PD_MAX_PULSE_MS);
  DebugLog_Write("#CSV,B:run,index,t_ms,mode,cal_id,error_roll/pitch_mdeg,rate_roll/pitch_mdps,demand_roll/pitch_mdps,desired_mask,projected_permille,pulse_ms,window,pulse,pulses,on_budget_ms,enabled_mask,actual_permille_FL/FR/RL/RR,body_age_ms\r\n");
  DebugLog_Write("#CSV,A:run,index,t_ms,enabled,blocked,cal_id,error_roll/pitch_mdeg,rate_roll/pitch_mdps,demand_roll/pitch_mdps,desired_mask,projected_permille,enabled_mask,actual_permille_FL/FR/RL/RR,control_updates,command_age_ms,body_age_ms,remote_required\r\n");
  if (IMU_PD_SHADOW_MODE != 0)
  {
    DebugLog_Write("#DIAG,imu_pd_shadow=1,NORMAL_CONTROL_LOCKED_OFF,diag_imu_calibrate=5s_stationary\r\n");
    DebugLog_Write("#CSV,P:run,index,t_ms,state,flags,cal_id,chassis_dt_ms,seat_rx_dt_ms,chassis_age_ms,seat_age_ms,rx_skew_ms,last_pd_ms,roll_error_mdeg,pitch_error_mdeg,heave_error_mmps2,roll_rate_mdps,pitch_rate_mdps,heave_derivative_mmps3,virtual_mask,virtual_permille_FL/FR/RL/RR\r\n");
  }
  DebugLog_Printf("#RESPONSE,enabled=%u,max_motors=2,allowed_masks=1/2/4/8/9/6,permit_ms=%lu,max_percent=%lu,max_ms=%lu,auto_start=0,encoder_delta_report_only=1,endstop_verified=0\r\n",
      MOTOR_RESPONSE_TEST_MODE, (unsigned long)MOTOR_RESPONSE_PERMIT_MS,
      (unsigned long)(MOTOR_RESPONSE_MAX_DUTY * 100.0f),
      (unsigned long)MOTOR_RESPONSE_MAX_PULSE_MS);
  DebugLog_Write("#CSV,R:run,index,t_ms,state,cal_id,flags,body_roll/pitch_mdeg,seat_roll/pitch_mdeg,body/seat_vertical_mmps2,body/seat_dt_ms,body/seat_age_ms,lease,enabled_mask,actual_permille_FL/FR/RL/RR\r\n");
  DebugLog_Printf("#DIAG,gear=%lu,ppr=%lu,ppr_confirmed=%u,cpr_provisional=%lu,max_percent=%lu,max_ms=%lu,max_motors=%u\r\n",
      (unsigned long)MOTOR_GEAR_RATIO, (unsigned long)MOTOR_ENCODER_PPR,
      MOTOR_ENCODER_PPR_CONFIRMED, (unsigned long)MOTOR_OUTPUT_COUNTS_PER_REV,
      (unsigned long)(COMMISSIONING_MAX_DUTY * 100.0f),
      (unsigned long)COMMISSIONING_MAX_PULSE_MS, MOTOR_MAX_SIMULTANEOUS_DRIVE);
  DebugLog_Write("#CSV,D:run,index,t_ms,phase,step,mask,requested_permille,enabled_mask,AB_bits,valid_bits,faults,loop_us\r\n");
  DebugLog_Write("#CSV,E:run,index,raw_FL/FR/RL/RR,count_FL/FR/RL/RR,delta_FL/FR/RL/RR,applied_permille_FL/FR/RL/RR\r\n");
  DebugLog_Write("#CSV,C:run,index,chassis_t_ms,Ax/Ay/Az_mg,Gx/Gy/Gz_mdps\r\n");
  DebugLog_Write("#CSV,S:run,index,seat_seq,seat_rx_t_ms,Ax/Ay/Az_mg,Gx/Gy/Gz_mdps\r\n");
}

void Commissioning_Task(bool actuators_ready, bool imu_ready)
{
  uint32_t now = HAL_GetTick();
  uint32_t index;
  actuators_available = actuators_ready;
  imu_available = imu_ready;
  if ((IMU_PD_SHADOW_MODE != 0) && (last_shadow_state != g_imu_shadow.state))
  {
    last_shadow_state = g_imu_shadow.state;
    Diag_ShadowStatus();
  }
  Diag_OffCycleTask(); /* Revoke an OFF-test owner before normal ON entry. */
  Diag_WebTask();
#if BODY_WEB_PD_MODE != 0
  Diag_WebOutputDiagnostics();
#endif
  if (Commissioning_IsOffCycleActive()) { /* Dedicated one-motor OFF bench owner. */ }
  else if (Commissioning_IsWebActive()) { /* AUTO/WEB driver owner; no legacy output API. */ }
  else if (Diag_FeedbackPhase()) { Diag_FeedbackTask(); }
  else if (Diag_ResponsePhase()) { Diag_ResponseTask(now); }
  else
  {
    if (!Commissioning_IsDriving()) { MotorDriver_DisableAll(); }
    if ((g_commissioning.phase == DIAG_QUIET) || Commissioning_IsDriving() ||
        ((g_commissioning.phase == DIAG_CAPTURE) && quiet_only))
    {
      for (index = 0U; index < MOTOR_COUNT; ++index)
      {
        int64_t count = Encoder_GetRelativeCount((MotorId)index);
        int64_t delta = count - previous_count[index];
        previous_count[index] = count;
        if (Commissioning_IsDriving())
        {
          int32_t speed = Diag_Int(fabsf(Encoder_GetSpeedCountsPerSecond((MotorId)index)));
          g_commissioning.pulse_travel[index] = Diag_AddTravel(
              g_commissioning.pulse_travel[index], delta);
          if (speed > g_commissioning.peak_cps[index]) { g_commissioning.peak_cps[index] = speed; }
        }
        else
        {
          g_commissioning.quiet_travel[index] = Diag_AddTravel(
              g_commissioning.quiet_travel[index], delta);
        }
      }
    }
    if ((g_commissioning.phase == DIAG_QUIET) || Commissioning_IsDriving())
    {
      if (!Diag_ReadyToMove(now))
      {
        Diag_Abort(FAULT_NONE, "fault, stale IMU, ACTIVE ON, or invalid timer/pin configuration");
      }
    }
    if ((g_commissioning.phase == DIAG_QUIET) &&
        ((now - phase_start_ms) >= COMMISSIONING_QUIET_MS))
    {
      bool quiet = true;
      for (index = 0U; index < MOTOR_COUNT; ++index)
      {
        if (g_commissioning.quiet_travel[index] > COMMISSIONING_MAX_QUIET_TRAVEL_COUNTS)
        {
          quiet = false;
        }
      }
      if (!quiet) { Diag_Abort(FAULT_ENCODER_DELTA_EXCEEDED, "encoder activity with all motors OFF"); }
      else { Diag_BeginDrive(); }
    }
    else if (Commissioning_IsDriving())
    {
      uint32_t elapsed = now - phase_start_ms;
      bool moving = true;
      bool within_travel = true;
      for (index = 0U; index < MOTOR_COUNT; ++index)
      {
        if ((g_commissioning.drive_mask & (1U << index)) != 0U)
        {
          if (g_commissioning.pulse_travel[index] > COMMISSIONING_MAX_PULSE_TRAVEL_COUNTS)
          {
            within_travel = false;
          }
          if (g_commissioning.pulse_travel[index] < COMMISSIONING_MIN_MOVEMENT_COUNTS)
          {
            moving = false;
          }
        }
      }
      if (!within_travel) { Diag_Abort(FAULT_POSITION_LIMIT, "pulse encoder-travel budget exceeded"); }
      else if ((elapsed >= COMMISSIONING_STALL_CHECK_MS) && !moving)
      {
        Diag_Abort(FAULT_ENCODER_INVALID, "no encoder response: low duty, blocked mechanism or missing feedback");
      }
      else if (g_commissioning.deadline_fired || (elapsed >= g_commissioning.pulse_ms))
      {
        MotorDriver_DisableAll();
        pulse_elapsed_ms = elapsed;
        g_commissioning.phase = DIAG_SETTLE;
        phase_start_ms = now;
        Diag_Event("coast");
        Diag_PrintSummary();
      }
    }
    else if ((g_commissioning.phase == DIAG_SETTLE) &&
             ((now - phase_start_ms) >= COMMISSIONING_SETTLE_MS))
    {
      if (six_active && (g_commissioning.step < 6U))
      {
        ++g_commissioning.step;
        g_commissioning.drive_mask = six_masks[g_commissioning.step - 1U];
        g_commissioning.requested_duty = (g_commissioning.step <= 4U) ?
            MOTOR_SEQUENCE_DUTY : -MOTOR_SEQUENCE_DUTY;
        for (index = 0U; index < MOTOR_COUNT; ++index)
        {
          g_commissioning.quiet_travel[index] = 0U;
          previous_count[index] = Encoder_GetRelativeCount((MotorId)index);
        }
        phase_start_ms = now;
        g_commissioning.phase = DIAG_QUIET;
        Diag_Event("quiet");
      }
      else
      {
        g_commissioning.phase = DIAG_COMPLETE;
        six_active = false;
        Diag_Event("complete");
      }
    }
    else if ((g_commissioning.phase == DIAG_CAPTURE) &&
             ((now - phase_start_ms) >= capture_duration_ms))
    {
      g_commissioning.phase = DIAG_COMPLETE;
      Diag_Event("capture_complete");
      if (quiet_only)
      {
        DebugLog_Printf("#QUIET,FL=%lu,FR=%lu,RL=%lu,RR=%lu,duration_ms=%lu\r\n",
            (unsigned long)g_commissioning.quiet_travel[0],
            (unsigned long)g_commissioning.quiet_travel[1],
            (unsigned long)g_commissioning.quiet_travel[2],
            (unsigned long)g_commissioning.quiet_travel[3],
            (unsigned long)capture_duration_ms);
      }
    }
    else if (g_commissioning.phase == DIAG_PROBE) { Diag_ProbeTask(); }
  }
  if (dump_active)
  {
    if (DebugLog_GetFreeByteCount() >= 800U)
    {
      if (dump_offset < dump_count)
      {
        Diag_PrintRecord(&g_commissioning_records[(dump_head + dump_offset++) %
                                                 COMMISSIONING_RECORD_COUNT]);
      }
      else
      {
        dump_active = false;
        Diag_Event("dump_complete");
        last_capture_ms = HAL_GetTick();
      }
    }
  }
  else if ((HAL_GetTick() - last_capture_ms) >= COMMISSIONING_CAPTURE_PERIOD_MS)
  {
    last_capture_ms = HAL_GetTick();
    Diag_Capture(last_capture_ms);
  }
}

bool Commissioning_HandleCommand(const char *action, const char *arg2,
                                 const char *arg3, const char *arg4)
{
  uint32_t duration;
  float duty;
  uint8_t mask;
  if (COMMISSIONING_MODE == 0) { return false; }
  if ((action == NULL) || (strcmp(action, "help") == 0))
  {
    DebugLog_Write("diag status | stop | quiet | encoder [fl|fr|rl|rr]\r\n");
    DebugLog_Write("diag capture <label> <100..30000 ms> | mark <label> | trace <on|off> | dump\r\n");
    DebugLog_Write("diag imu <status|calibrate|reset> : 5s stationary calibration, virtual PD only\r\n");
    DebugLog_Write("diag feedback status | target <roll_deg> <pitch_deg> | gains <kp_1_per_s> <kd> | arm | once | p [100..1000 ms] | pd [100..1000 ms]\r\n");
    DebugLog_Write("diag web status | gains <kp_1_per_s> <kd> | stop : calibrated chassis PD via web OFF->ON\r\n");
    DebugLog_Write("diag offcycle status | stop : web OFF starts moving bench cycle; diag stop latches it OFF until restart\r\n");
    if (IMU_PD_SHADOW_MODE != 0)
    {
      DebugLog_Write("IMU_PD_SHADOW_MODE=1: legacy pulse/six/arm locked; chassis runtime and optional diagnostic tests only\r\n");
      DebugLog_Printf("diag response <status|arm> | diag response <fl|fr|rl|rr|flrr|frrl> <-%lu..%lu percent> <20..%lu ms>\r\n",
          (unsigned long)(MOTOR_RESPONSE_MAX_DUTY * 100.0f),
          (unsigned long)(MOTOR_RESPONSE_MAX_DUTY * 100.0f),
          (unsigned long)MOTOR_RESPONSE_MAX_PULSE_MS);
      return true;
    }
    DebugLog_Write("diag pulse <fl|fr|rl|rr|flrr|frrl> <-30..30 percent> <20..250 ms>\r\n");
    DebugLog_Write("diag six : original six sets, +30/-30 percent, 250 ms, explicit start only\r\n");
    return true;
  }
  if (strcmp(action, "status") == 0) { Diag_Status(); return true; }
  if (strcmp(action, "stop") == 0) { Commissioning_Stop(); return true; }
  if (strcmp(action, "offcycle") == 0) {
    if (arg2 == NULL || strcmp(arg2, "status") == 0) { Diag_OffCycleStatus(); return true; }
    if (strcmp(arg2, "stop") == 0) { Commissioning_Stop(); return true; }
    return false;
  }
  if (strcmp(action, "web") == 0)
  {
    if (arg2 == NULL || strcmp(arg2, "status") == 0) {
      DebugLog_Printf("#WEBPD,status,version=8,revision=%u,available=%u,enabled=%u,blocked=%u,ready=%u,window=%u,outputs_off=%u,cal_id=%lu,kp_milli=%ld,kd_milli=%ld,max_percent=40,control=PULSE_GUARDED,control_updates=%lu,stop_reason=%lu,auto_start=%u,remote_required=%u\r\n",
          BODY_WEB_TUNING_REVISION, BODY_WEB_PD_MODE, g_body_web.enabled, g_body_web.blocked, Diag_BodyReady(true),
          MotorDriver_IsWebControlActive(), MotorDriver_AreAllDisabled(),
          (unsigned long)g_imu_shadow.calibration_id, (long)Diag_Int(g_body_web.kp*1000.0f),
          (long)Diag_Int(g_body_web.kd*1000.0f), (unsigned long)g_body_web.control_updates,
          (unsigned long)g_body_web.stop_reason, BODY_AUTO_START, web_remote_requested);
      DebugLog_Printf("#WEBPD,safety,pulses=%lu,window_starts=%lu,reserved_on_ms=%lu,rest_remaining_ms=%lu,reason_name=%s,max_pulse_ms=%lu,min_rest_ms=%lu,window_ms=%lu,max_starts=%lu,max_on_ms=%lu\r\n",
          (unsigned long)MotorDriver_GetWebPulseCount(), (unsigned long)MotorDriver_GetWebWindowStarts(),
          (unsigned long)MotorDriver_GetWebWindowOnMs(), (unsigned long)MotorDriver_GetWebRestRemainingMs(),
          Diag_WebStopName(g_body_web.stop_reason), (unsigned long)BODY_WEB_MAX_PULSE_MS,
          (unsigned long)BODY_WEB_COAST_MS, (unsigned long)BODY_WEB_BUDGET_WINDOW_MS,
          (unsigned long)BODY_WEB_MAX_STARTS_IN_WINDOW,
          (unsigned long)BODY_WEB_MAX_ON_IN_WINDOW_MS);
      DebugLog_Printf("#WEBPD,response_guard,angle_mdeg=%ld,before_angle_mdeg=%ld,growth_pending=%lu,held_ms=%lu,required_hold_ms=%lu,threshold_mdeg=%ld,rate_excluded_from_growth=1\r\n",
          (long)Diag_Int(g_body_web.response_angle_deg*1000.0f),
          (long)Diag_Int(g_body_web.before_pulse_angle_deg*1000.0f),
          (unsigned long)g_body_web.error_growth_pending,
          (unsigned long)g_body_web.error_growth_elapsed_ms,
          (unsigned long)BODY_WEB_ERROR_GROWTH_HOLD_MS,
          (long)Diag_Int(BODY_WEB_ERROR_GROWTH_DEG*1000.0f));
      Diag_WebConfiguration();
      Diag_OffCycleStatus();
      return true;
    }
    if (strcmp(arg2, "stop") == 0) { Commissioning_Stop(); return true; }
    if (strcmp(arg2, "gains") == 0) {
      float kp, kd;
      if (BODY_WEB_PD_MODE == 0 || Commissioning_IsBusy() || dump_active ||
          !MotorDriver_AreAllDisabled() || !Diag_ParseFloat(arg3, &kp) ||
          !Diag_ParseFloat(arg4, &kd) || kp <= 0.0f || kp > BODY_PD_MAX_KP ||
          kd < 0.0f || kd > BODY_PD_MAX_KD) {
        DebugLog_Write("ERR web gains require idle/OFF, 0<Kp<=10, 0<=Kd<=1\r\n");
      } else {
        g_body_web.kp = kp; g_body_web.kd = kd;
        DebugLog_Write("#WEBPD,gains_configured,outputs_off=1\r\n");
      }
      return true;
    }
    DebugLog_Write("ERR diag web status|gains <kp> <kd>|stop\r\n");
    return true;
  }
  if (strcmp(action, "feedback") == 0)
  {
    bool ready = Diag_FeedbackReference();
    if (arg2 == NULL || strcmp(arg2, "status") == 0)
    {
      DebugLog_Printf("#FEEDBACK,status,version=6,enabled=%u,ready=%u,permit=%u,window=%u,outputs_off=%u,cal_id=%lu,kp_milli=%ld,kd_milli=%ld,target_roll_mdeg=%ld,target_pitch_mdeg=%ld,max_motors=2,max_percent=40,runtime_max_percent=%lu,max_run_ms=%lu,max_pulses=%lu,max_on_ms=%lu,direction_checked=%lu,p_checked=%lu,stop_reason=%u\r\n",
          BODY_PD_TEST_MODE, ready ? 1U : 0U, feedback_permit &&
              (uint32_t)(HAL_GetTick() - feedback_permit_tick) < MOTOR_RESPONSE_PERMIT_MS,
          MotorDriver_IsFeedbackWindowActive() ? 1U : 0U, MotorDriver_AreAllDisabled() ? 1U : 0U,
          (unsigned long)g_body_feedback.calibration_id,
          (long)Diag_Int(g_body_feedback.kp*1000.0f), (long)Diag_Int(g_body_feedback.kd*1000.0f),
          (long)Diag_Int(g_body_feedback.offset_deg[0]*1000.0f),
          (long)Diag_Int(g_body_feedback.offset_deg[1]*1000.0f),
          (unsigned long)(MotorDriver_GetDutyLimit()*100.0f), (unsigned long)BODY_PD_MAX_RUN_MS,
          (unsigned long)BODY_PD_MAX_PULSES, (unsigned long)BODY_PD_MAX_ON_MS,
          (unsigned long)g_body_feedback.direction_checked, (unsigned long)g_body_feedback.p_checked,
          (unsigned)MotorDriver_GetFeedbackStopReason());
      return true;
    }
    if (BODY_PD_TEST_MODE == 0 || Commissioning_IsBusy() || dump_active)
    { DebugLog_Write("ERR feedback disabled or busy; diag stop first\r\n"); return true; }
    if (strcmp(arg2, "target") == 0 || strcmp(arg2, "gains") == 0)
    {
      float first, second;
      bool target = strcmp(arg2, "target") == 0;
      feedback_permit = response_permit = false;
      if (!MotorDriver_AreAllDisabled() || !Diag_ParseFloat(arg3, &first) ||
          !Diag_ParseFloat(arg4, &second) ||
          (target && (!ready || fabsf(first) > BODY_PD_TARGET_MAX_DEG ||
                     fabsf(second) > BODY_PD_TARGET_MAX_DEG)) ||
          (!target && (first <= 0.0f || first > BODY_PD_MAX_KP || second < 0.0f || second > BODY_PD_MAX_KD)))
      { DebugLog_Write("ERR feedback target: calibrated, +/-1 deg; gains: 0<Kp<=10, 0<=Kd<=1; outputs OFF\r\n"); return true; }
      if (target) { g_body_feedback.offset_deg[0] = first; g_body_feedback.offset_deg[1] = second; }
      else { g_body_feedback.kp = first; g_body_feedback.kd = second; g_body_feedback.p_checked = 0U; }
      DebugLog_Printf("#FEEDBACK,configured=%s,first_milli=%ld,second_milli=%ld,outputs_off=1\r\n",
          arg2, (long)Diag_Int(first*1000.0f), (long)Diag_Int(second*1000.0f));
      return true;
    }
    if (strcmp(arg2, "arm") == 0)
    {
      feedback_permit = response_permit = false;
      if (!ready || !MotorDriver_AreAllDisabled() || MotorDriver_GetDutyLimit() < MOTOR_RESPONSE_MAX_DUTY)
      { DebugLog_Write("ERR feedback arm needs calibrated/fresh chassis, ACTIVE OFF, runtime cap 40%, outputs OFF\r\n"); return true; }
      feedback_permit_tick = HAL_GetTick();
      feedback_permit = true;
      DebugLog_Write("#FEEDBACK,permit=ONE_COMMAND_WITHIN_5s,outputs_off=1,body_only=1,no_endstop_cutoff\r\n");
      return true;
    }
    bool permitted = feedback_permit &&
        (uint32_t)(HAL_GetTick() - feedback_permit_tick) < MOTOR_RESPONSE_PERMIT_MS;
    feedback_permit = response_permit = false;
    BodyPdMode mode = BODY_PD_PD;
    bool known = strcmp(arg2, "once") == 0 || strcmp(arg2, "p") == 0 || strcmp(arg2, "pd") == 0;
    if (strcmp(arg2, "once") == 0) { mode = BODY_PD_VERIFY; }
    else if (strcmp(arg2, "p") == 0) { mode = BODY_PD_P; }
    duration = mode == BODY_PD_VERIFY ? BODY_PD_MAX_PULSE_MS : BODY_PD_MAX_RUN_MS;
    if (!known || !permitted || !ready || !MotorDriver_AreAllDisabled() ||
        (arg3 != NULL && !Diag_ParseU32(arg3, &duration)) || arg4 != NULL ||
        duration < BODY_PD_MAX_PULSE_MS || duration > BODY_PD_MAX_RUN_MS ||
        (mode == BODY_PD_VERIFY && duration != BODY_PD_MAX_PULSE_MS) ||
        MotorDriver_GetDutyLimit() < MOTOR_RESPONSE_MAX_DUTY ||
        !BodyPd_Init(&feedback_context, g_body_feedback.kp, g_body_feedback.kd))
    { DebugLog_Write("ERR feedback: one-use arm, calibrated fresh chassis, once=100ms or p/pd=100..1000ms, outputs OFF\r\n"); return true; }
    g_body_feedback.mode = mode;
    g_body_feedback.run_ms = duration;
    if (!Diag_FeedbackDecision())
    { DebugLog_Write("ERR feedback pose/rate bounds or invalid calculation\r\n"); return true; }
    g_commissioning.drive_mask = 0U;
    g_commissioning.requested_duty = 0.0f;
    g_commissioning.pulse_ms = 0U;
    Diag_NewRun("body_feedback", DIAG_FEEDBACK_PRE);
    feedback_run = true;
    feedback_first_duty = 0.0f;
    DebugLog_Printf("#FEEDBACK,begin,run=%lu,mode=%u,run_ms=%lu,kp_milli=%ld,kd_milli=%ld,target_roll_mdeg=%ld,target_pitch_mdeg=%ld,cal_id=%lu,pre_ms=%lu,post_ms=%lu,heave=OFF,seat=REPORT_ONLY,encoder=UNTRUSTED_REPORT_ONLY\r\n",
        (unsigned long)g_commissioning.run_id, (unsigned)mode, (unsigned long)duration,
        (long)Diag_Int(g_body_feedback.kp*1000.0f), (long)Diag_Int(g_body_feedback.kd*1000.0f),
        (long)Diag_Int(g_body_feedback.offset_deg[0]*1000.0f),
        (long)Diag_Int(g_body_feedback.offset_deg[1]*1000.0f),
        (unsigned long)g_body_feedback.calibration_id, (unsigned long)MOTOR_RESPONSE_PRE_MS,
        (unsigned long)MOTOR_RESPONSE_POST_MS);
    return true;
  }
  if (strcmp(action, "response") == 0)
  {
    if ((arg2 == NULL) || (strcmp(arg2, "status") == 0))
    {
      DebugLog_Printf("#RESPONSE,version=6,mode=%u,permit=%u,lease=%u,blocking_fault=0x%08lX,seat_rx_ms=%lu,max_motors=2,max_percent=%lu,max_ms=%lu,outputs_off=%u,pre_ms=%lu,post_ms=%lu,runtime_max_percent=%lu\r\n",
          MOTOR_RESPONSE_TEST_MODE, response_permit &&
              ((HAL_GetTick() - response_permit_tick) < MOTOR_RESPONSE_PERMIT_MS),
          MotorDriver_IsResponsePulseActive() ? 1U : 0U,
          (unsigned long)MotorDriver_ResponseBlockingFaults(),
          (unsigned long)g_imu_shadow.dt_ms[1],
          (unsigned long)(MOTOR_RESPONSE_MAX_DUTY * 100.0f),
          (unsigned long)MOTOR_RESPONSE_MAX_PULSE_MS,
          MotorDriver_AreAllDisabled() ? 1U : 0U,
          (unsigned long)MOTOR_RESPONSE_PRE_MS,
          (unsigned long)MOTOR_RESPONSE_POST_MS,
          (unsigned long)(MotorDriver_GetDutyLimit() * 100.0f));
      return true;
    }
    if (Commissioning_IsBusy() || dump_active)
    {
      DebugLog_Write("ERR response busy; diag stop first\r\n");
      return true;
    }
    if (strcmp(arg2, "arm") == 0)
    {
      response_permit = false;
      feedback_permit = false;
      if (!MotorDriver_AreAllDisabled() || !Diag_ResponseReady())
      {
        DebugLog_Write("ERR response arm needs calibrated fresh IMUs, ACTIVE OFF and no blocking fault\r\n");
        return true;
      }
      response_permit_tick = HAL_GetTick();
      response_permit = true;
      DebugLog_Write("#RESPONSE,permit=ONE_COMMAND_WITHIN_5s,outputs=OFF,no_endstop_cutoff,keep_mechanism_clear\r\n");
      return true;
    }
    bool permitted = response_permit &&
        ((HAL_GetTick() - response_permit_tick) < MOTOR_RESPONSE_PERMIT_MS);
    response_permit = false; /* Consume even a malformed request; never retry. */
    mask = Diag_Mask(arg2);
    if (!permitted || !Diag_ResponseMaskAllowed(mask) ||
        !Diag_ParseDuty(arg3, MOTOR_RESPONSE_MAX_DUTY, &duty) ||
        !Diag_ParseU32(arg4, &duration) ||
        (fabsf(duty) > MOTOR_RESPONSE_MAX_DUTY) || (duration < 20U) ||
        (fabsf(duty) > MotorDriver_GetDutyLimit()) ||
        (duration > MOTOR_RESPONSE_MAX_PULSE_MS) || !Diag_ResponseReady() ||
        !MotorDriver_AreAllDisabled())
    {
      DebugLog_Printf("ERR response: one-use arm required, FL/FR/RL/RR/FL+RR/FR+RL only, <=%lu%%, 20..%lums, calibrated/fresh IMUs\r\n",
          (unsigned long)(MOTOR_RESPONSE_MAX_DUTY * 100.0f),
          (unsigned long)MOTOR_RESPONSE_MAX_PULSE_MS);
      return true;
    }
    quiet_only = false;
    six_active = false;
    g_commissioning.drive_mask = mask;
    g_commissioning.requested_duty = duty;
    g_commissioning.pulse_ms = duration;
    response_calibration_id = g_imu_shadow.calibration_id;
    Diag_NewRun("response", DIAG_RESPONSE_WAIT);
    response_run = true;
    DebugLog_Printf("#RESPONSE,run=%lu,mask=%u,requested_permille=%ld,pulse_ms=%lu,cal_id=%lu,pre_ms=%lu,post_ms=%lu,encoder=UNTRUSTED_REPORT_ONLY,no_freshness_or_pose_abort,no_closed_loop_PD\r\n",
        (unsigned long)g_commissioning.run_id, mask, (long)Diag_Int(duty * 1000.0f),
        (unsigned long)duration, (unsigned long)response_calibration_id,
        (unsigned long)MOTOR_RESPONSE_PRE_MS,
        (unsigned long)MOTOR_RESPONSE_POST_MS);
    return true;
  }
  if (strcmp(action, "trace") == 0)
  {
    if ((arg2 != NULL) && (strcmp(arg2, "on") == 0))
    { trace_enabled = true; DebugLog_Write("#DIAG,trace=1\r\n"); }
    else if ((arg2 != NULL) && (strcmp(arg2, "off") == 0))
    { trace_enabled = false; DebugLog_Write("#DIAG,trace=0\r\n"); }
    else { DebugLog_Write("ERR diag trace <on|off>\r\n"); }
    return true;
  }
  if (strcmp(action, "mark") == 0)
  {
    if (Diag_SetLabel(arg2)) { Diag_Event("mark"); }
    else { DebugLog_Write("ERR label: 1..23 letters/digits/_/-\r\n"); }
    return true;
  }
  if (strcmp(action, "imu") == 0)
  {
    if (IMU_PD_SHADOW_MODE == 0) { DebugLog_Write("ERR shadow mode disabled\r\n"); return true; }
    if ((arg2 == NULL) || (strcmp(arg2, "status") == 0)) { Diag_ShadowStatus(); return true; }
    if (Commissioning_IsBusy() || dump_active)
    {
      DebugLog_Write("ERR diagnostic busy; diag stop first\r\n");
      return true;
    }
    MotorDriver_DisableAll();
    response_permit = false;
    feedback_permit = false;
    g_body_feedback.calibration_id = 0U;
    g_body_feedback.direction_checked = g_body_feedback.p_checked = 0U;
    if (strcmp(arg2, "reset") == 0)
    {
      ImuShadow_Init();
      DebugLog_Write("#IMUCAL,reset,calibration_not_persistent,outputs=LOCKED_OFF\r\n");
    }
    else if (strcmp(arg2, "calibrate") == 0)
    {
      if (!ImuShadow_BeginCalibration(HAL_GetTick()))
      {
        DebugLog_Write("ERR calibration needs fresh chassis+seat data and outputs OFF\r\n");
        return true;
      }
      quiet_only = false;
      six_active = false;
      g_commissioning.drive_mask = 0U;
      g_commissioning.requested_duty = 0.0f;
      Diag_NewRun("imu_cal", DIAG_CAPTURE);
      capture_duration_ms = IMU_SHADOW_CALIBRATION_MS + 20U;
      DebugLog_Write("#IMUCAL,begin,keep_chassis_and_seat_STILL_for_5s,outputs=LOCKED_OFF\r\n");
    }
    else { DebugLog_Write("ERR diag imu <status|calibrate|reset>\r\n"); }
    return true;
  }
  if (Commissioning_IsBusy() || dump_active)
  {
    DebugLog_Write("ERR diagnostic busy; diag stop first\r\n");
    return true;
  }
  if (strcmp(action, "dump") == 0)
  {
    /* Include any terminal record not yet captured before freezing the dump. */
    if (!record_frozen && ((g_commissioning.phase == DIAG_COMPLETE) ||
                           (g_commissioning.phase == DIAG_ABORTED)))
    {
      Diag_Capture(HAL_GetTick());
    }
    dump_head = (record_head + COMMISSIONING_RECORD_COUNT -
                 g_commissioning.stored_records) % COMMISSIONING_RECORD_COUNT;
    dump_count = g_commissioning.stored_records;
    dump_offset = 0U;
    dump_active = true;
    Diag_Event("dump_begin");
    return true;
  }
  if ((strcmp(action, "capture") == 0) || (strcmp(action, "quiet") == 0))
  {
    quiet_only = strcmp(action, "quiet") == 0;
    duration = 5000U;
    if (!quiet_only && (!Diag_ParseU32(arg3, &duration) ||
                       (duration < 100U) || (duration > 30000U) || !Diag_SetLabel(arg2)))
    {
      DebugLog_Write("ERR diag capture <label> <100..30000 ms>\r\n");
      return true;
    }
    g_commissioning.drive_mask = 0U;
    g_commissioning.requested_duty = 0.0f;
    six_active = false;
    Diag_NewRun(quiet_only ? "quiet" : arg2, DIAG_CAPTURE);
    capture_duration_ms = duration;
    return true;
  }
  if (strcmp(action, "encoder") == 0)
  {
    mask = (arg2 == NULL) ? 15U : Diag_Mask(arg2);
    if (!actuators_available || (mask == 0U))
    {
      DebugLog_Write("ERR encoder not initialized or invalid motor name\r\n");
      return true;
    }
    g_commissioning.drive_mask = 0U;
    g_commissioning.requested_duty = 0.0f;
    six_active = false;
    Diag_NewRun("encoder_probe", DIAG_PROBE);
    probe_mask = mask;
    probe_next = 0U;
    return true;
  }
  if ((strcmp(action, "pulse") == 0) || (strcmp(action, "six") == 0))
  {
    if (IMU_PD_SHADOW_MODE != 0)
    {
      DebugLog_Write("ERR legacy pulse/six locked; use explicitly armed single-motor response test\r\n");
      return true;
    }
    bool six = strcmp(action, "six") == 0;
    mask = six ? six_masks[0] : Diag_Mask(arg2);
    duty = MOTOR_SEQUENCE_DUTY;
    duration = MOTOR_SEQUENCE_RUN_MS;
    if (!six && ((mask == 0U) ||
                 !Diag_ParseDuty(arg3, COMMISSIONING_MAX_DUTY, &duty) ||
                 !Diag_ParseU32(arg4, &duration)))
    {
      DebugLog_Write("ERR diag pulse <motor-set> <signed percent> <ms>\r\n");
      return true;
    }
    if ((duration < 20U) || (duration > COMMISSIONING_MAX_PULSE_MS) ||
        (fabsf(duty) > COMMISSIONING_MAX_DUTY) || !Diag_ReadyToMove(HAL_GetTick()))
    {
      DebugLog_Write("ERR motion needs healthy encoders, fresh chassis+seat IMUs, ACTIVE OFF, no critical fault; <=30%, <=250ms\r\n");
      return true;
    }
    quiet_only = false;
    six_active = six;
    g_commissioning.drive_mask = mask;
    g_commissioning.requested_duty = duty;
    g_commissioning.pulse_ms = duration;
    Diag_NewRun(six ? "six" : "pulse", DIAG_QUIET);
    return true;
  }
  DebugLog_Write("ERR unknown diag command; diag help\r\n");
  return true;
}
