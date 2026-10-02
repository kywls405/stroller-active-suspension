#ifndef COMMISSIONING_H
#define COMMISSIONING_H

#include "app_types.h"
#include "app_config.h"
#include "encoder.h"
#include "mpu6050.h"
#include "uno_uart.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  DIAG_IDLE = 0, DIAG_QUIET, DIAG_DRIVE, DIAG_SETTLE,
  DIAG_CAPTURE, DIAG_COMPLETE, DIAG_ABORTED, DIAG_PROBE,
  DIAG_RESPONSE_WAIT, DIAG_RESPONSE_DRIVE, DIAG_RESPONSE_SETTLE,
  DIAG_FEEDBACK_PRE, DIAG_FEEDBACK_RUN, DIAG_FEEDBACK_POST, DIAG_WEB_BODY_PD,
  DIAG_OFF_CYCLE /* Append only: preserve existing diagnostic/wire phase values. */
} CommissioningPhase;

typedef struct
{
  uint32_t index;
  uint32_t time_ms;
  uint32_t chassis_time_ms;
  uint32_t seat_time_ms;
  uint32_t seat_sequence;
  uint32_t faults;
  uint32_t loop_interval_us;
  int64_t encoder_count[MOTOR_COUNT];
  uint32_t encoder_raw[MOTOR_COUNT];
  int32_t encoder_delta[MOTOR_COUNT];
  int32_t chassis_accel_mg[3];
  int32_t chassis_gyro_mdps[3];
  int32_t seat_accel_mg[3];
  int32_t seat_gyro_mdps[3];
  int16_t applied_permille[MOTOR_COUNT];
  int16_t requested_permille;
  uint8_t phase;
  uint8_t step;
  uint8_t drive_mask;
  uint8_t enabled_mask;
  uint8_t ab_bits;
  uint8_t valid_bits; /* bit0 chassis, bit1 seat, bit2 chassis fresh, bit3 seat fresh */
} CommissioningRecord;

typedef struct
{
  uint32_t version;
  uint32_t run_id;
  uint32_t time_ms;
  uint32_t phase;
  uint32_t step;
  uint32_t drive_mask;
  uint32_t pulse_ms;
  uint32_t deadline_ms;
  uint32_t deadline_fired;
  uint32_t stored_records;
  uint32_t overwritten_records;
  uint32_t trace_skipped;
  uint32_t faults;
  uint32_t debug_dropped_bytes;
  uint32_t telemetry_drops;
  uint32_t control_overruns;
  uint32_t max_loop_interval_us;
  uint32_t quiet_travel[MOTOR_COUNT];
  uint32_t pulse_travel[MOTOR_COUNT];
  int32_t peak_cps[MOTOR_COUNT];
  float requested_duty;
  char label[24];
  Mpu6050Sample chassis;
  UnoControlCommand seat;
  EncoderHardwareSnapshot encoder_hardware[MOTOR_COUNT];
  EncoderInputProbe encoder_probe[MOTOR_COUNT];
  CommissioningRecord latest;
} CommissioningSnapshot;

/* Read these with Live Expressions; do not halt the CPU during a motor pulse. */
extern volatile CommissioningSnapshot g_commissioning;
extern CommissioningRecord g_commissioning_records[COMMISSIONING_RECORD_COUNT];

typedef struct
{
  uint32_t mode, calibration_id, run_ms;
  uint32_t direction_checked, p_checked;
  float kp, kd;
  float reference_deg[2], offset_deg[2], target_deg[2];
  float error_deg[2], rate_dps[2], demand_dps[2];
  float projected_duty;
  uint32_t requested_mask, requested_pulse_ms;
  float error_norm_before, error_norm_after;
} BodyFeedbackSnapshot;
extern volatile BodyFeedbackSnapshot g_body_feedback;
typedef enum {
  BODY_WEB_STOP_NONE = 0, BODY_WEB_STOP_OFF, BODY_WEB_STOP_COMMAND,
  BODY_WEB_STOP_INPUT, BODY_WEB_STOP_TILT_RATE, BODY_WEB_STOP_OUTPUT,
  BODY_WEB_STOP_DRIVE_BUDGET, BODY_WEB_STOP_EXTERNAL, BODY_WEB_STOP_CALIBRATION,
  BODY_WEB_STOP_ERROR_GROWING, BODY_WEB_STOP_NO_RESPONSE, BODY_WEB_STOP_EPISODE
} BodyWebStop;
typedef struct {
  uint32_t enabled, blocked, calibration_id, stop_reason;
  float kp, kd, error_deg[2], rate_dps[2], demand_dps[2], projected_duty;
  uint32_t requested_mask, control_updates;
  uint32_t requested_pulse_ms, pulses, window_on_ms, window_starts, rest_ms;
  float response_metric;
  float response_angle_deg;
  float before_pulse_angle_deg;
  uint32_t error_growth_pending;
  uint32_t error_growth_elapsed_ms;
} BodyWebSnapshot;
extern volatile BodyWebSnapshot g_body_web;

typedef enum {
  OFF_CYCLE_STOP_NONE = 0, OFF_CYCLE_STOP_ON, OFF_CYCLE_STOP_EXTERNAL,
  OFF_CYCLE_STOP_COMMAND, OFF_CYCLE_STOP_INPUT, OFF_CYCLE_STOP_TILT_RATE,
  OFF_CYCLE_STOP_DRIVER
} OffCycleStop;
typedef struct {
  uint32_t enabled, blocked, stop_reason, step, cycles, pulses, calibration_id;
  uint32_t paused, remaining_ms, pause_count, command_age_ms, command_flags, recovery_ms;
} OffCycleSnapshot;
extern volatile OffCycleSnapshot g_off_cycle;

void Commissioning_Init(void);
void Commissioning_Task(bool actuators_ready, bool imu_ready);
void Commissioning_SafetyTick(uint32_t now_ms);
void Commissioning_Stop(void);
bool Commissioning_IsBusy(void);
bool Commissioning_IsDriving(void);
bool Commissioning_IsWebActive(void);
bool Commissioning_IsOffCycleActive(void);
bool Commissioning_HasBlockingFaults(void);
bool Commissioning_HandleCommand(const char *action, const char *arg2,
                                 const char *arg3, const char *arg4);

#endif /* COMMISSIONING_H */
