#ifndef MOTOR_H
#define MOTOR_H

#include "app_types.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int8_t pwm_sign;
  int8_t encoder_sign;
  float max_duty;
  int64_t position_min_count;
  int64_t position_max_count;
  bool limits_enabled;
} MotorConfig;

typedef struct
{
  bool enabled;
  float target_command;
  float applied_command;
  uint32_t rpwm_compare;
  uint32_t lpwm_compare;
} MotorState;

bool MotorDriver_Init(void);
bool MotorDriver_StartPwm(void);
bool MotorDriver_StartPwmForMotor(MotorId id);
bool MotorDriver_Enable(MotorId id);
void MotorDriver_Disable(MotorId id);
bool MotorDriver_EnableAll(void);
void MotorDriver_DisableAll(void);
bool MotorDriver_SetDuty(MotorId id, float signed_duty);
void MotorDriver_Stop(MotorId id);
void MotorDriver_StopAll(void);
bool MotorDriver_IsEnabled(MotorId id);
bool MotorDriver_AreAllDisabled(void);
void MotorDriver_Update(void);
const MotorState *MotorDriver_GetState(MotorId id);
const MotorConfig *MotorDriver_GetConfig(MotorId id);
bool MotorDriver_SetDutyLimit(float normalized_limit);
float MotorDriver_GetDutyLimit(void);

/* Exclusive one/two-motor response lease. Never used by ACTIVE/manual/position control. */
bool MotorDriver_StartResponsePulse(MotorId id, float signed_duty, uint32_t ms);
bool MotorDriver_StartResponsePulseMask(uint8_t mask, float signed_duty, uint32_t ms);
bool MotorDriver_IsResponsePulseActive(void);
void MotorDriver_ResponseSafetyTick(uint32_t now_ms);
uint32_t MotorDriver_ResponseBlockingFaults(void);

/* Independent IRQ-owned whole-trial gate; pulse expiry does not extend it. */
typedef enum {
  MOTOR_FEEDBACK_NONE = 0, MOTOR_FEEDBACK_DEADLINE, MOTOR_FEEDBACK_STALE,
  MOTOR_FEEDBACK_FAULT, MOTOR_FEEDBACK_EXTERNAL_STOP, MOTOR_FEEDBACK_DRIVE_BUDGET,
  MOTOR_FEEDBACK_COMMAND_PAUSE /* OFF bench only; never auto-clears an external/fault stop. */
} MotorFeedbackStop;
bool MotorDriver_BeginFeedbackWindow(uint32_t ms, uint32_t body_sample_ms);
bool MotorDriver_FeedbackHeartbeat(uint32_t body_sample_ms);
bool MotorDriver_StartFeedbackPulseMask(uint8_t mask, float signed_duty, uint32_t ms);
void MotorDriver_FeedbackCoastPulse(void);
bool MotorDriver_IsFeedbackWindowActive(void);
uint32_t MotorDriver_GetFeedbackPulseCount(void);
uint32_t MotorDriver_GetFeedbackOnBudgetMs(void);
MotorFeedbackStop MotorDriver_GetFeedbackStopReason(void);
/* Web ownership is exclusive of TTL leases. A revoked session cannot renew. */
bool MotorDriver_BeginWebControl(uint32_t body_ms, uint32_t command_ms, bool remote_required);
bool MotorDriver_WebHeartbeat(uint32_t body_ms, uint32_t command_ms, bool remote_required);
/* v8 finite pulse. Repeated demands NEVER extend a live deadline. A changed
 * pair/sign stops immediately, then all starts obey the mandatory OFF time.
 * true may mean waiting; inspect pulse count/actual PWM, not the demand. */
bool MotorDriver_ApplyWebOutput(uint8_t mask, float duty, uint32_t pulse_ms);
bool MotorDriver_IsWebControlActive(void);
bool MotorDriver_IsWebOutputActive(void);
MotorFeedbackStop MotorDriver_GetWebStopReason(void);
uint32_t MotorDriver_GetWebPulseCount(void);
uint32_t MotorDriver_GetWebWindowOnMs(void);
uint32_t MotorDriver_GetWebWindowStarts(void);
uint32_t MotorDriver_GetWebRestRemainingMs(void);

/* Separate OFF bench owner; never broadens TTL response or ON PD limits.
 * One <=200 ms segment at a time; interrupted directions use the remainder.
 * Command age pauses PWM; a general stop revokes the owner permanently. */
bool MotorDriver_BeginOffCycle(uint32_t body_ms, uint32_t command_ms);
bool MotorDriver_OffCycleHeartbeat(uint32_t body_ms, uint32_t command_ms);
bool MotorDriver_StartOffCyclePulse(MotorId id, bool positive);
bool MotorDriver_StartOffCyclePulseMs(MotorId id, bool positive, uint32_t remaining_ms);
bool MotorDriver_ResumeOffCycle(void);
bool MotorDriver_IsOffCyclePaused(void);
bool MotorDriver_IsOffCycleActive(void);
bool MotorDriver_IsOffCycleOutputActive(void);
MotorFeedbackStop MotorDriver_GetOffCycleStopReason(void);
uint32_t MotorDriver_GetOffCyclePulseCount(void);
uint32_t MotorDriver_GetOffCycleRestRemainingMs(void);
uint32_t MotorDriver_GetOffCycleLastElapsedMs(void);
uint32_t MotorDriver_GetOffCyclePauseCommandAgeMs(void);
uint32_t MotorDriver_GetOffCycleRecoveryMs(void);

/* Battery-start, one-motor timed cycle. No IMU, encoder or UART authority.
 * Foreground heartbeat + IRQ deadline still revoke stalled/faulted output. */
bool MotorDriver_BeginStandaloneCycle(void);
bool MotorDriver_StandaloneHeartbeat(void);
bool MotorDriver_StartStandalonePulse(MotorId id, bool positive);
bool MotorDriver_IsStandaloneActive(void);
bool MotorDriver_IsStandaloneOutputActive(void);
uint32_t MotorDriver_GetStandaloneRestMs(void);
uint32_t MotorDriver_GetStandaloneLastElapsedMs(void);
uint32_t MotorDriver_StandaloneBlockingFaults(void);
MotorFeedbackStop MotorDriver_GetStandaloneStopReason(void);

/* Register observations, NOT motor motion, pin waveforms, voltage or current.
 * IRQ records into a bounded RAM queue; only foreground formats UART text. */
typedef enum {
  MOTOR_WEB_PULSE_START = 0, MOTOR_WEB_PULSE_DEADLINE,
  MOTOR_WEB_PULSE_ZERO_DEMAND, MOTOR_WEB_PULSE_OUTPUT_CHANGE,
  MOTOR_WEB_PULSE_EXTERNAL_STOP, MOTOR_WEB_PULSE_STALE,
  MOTOR_WEB_PULSE_FAULT, MOTOR_WEB_PULSE_DRIVE_BUDGET
} MotorWebPulseReason;
typedef struct {
  uint32_t pulse_id, start_ms, time_ms, requested_ms, elapsed_ms;
  int32_t duty_permille;
  uint8_t mask, en_latch_mask, en_input_mask, rpwm_ready_mask, lpwm_ready_mask;
  MotorWebPulseReason reason;
  bool off_cycle; /* Separate log prefix; OFF requests are not ON PD doses. */
  bool standalone_cycle;
  uint32_t rpwm_compare[MOTOR_COUNT], lpwm_compare[MOTOR_COUNT];
  uint32_t rpwm_arr[MOTOR_COUNT], lpwm_arr[MOTOR_COUNT];
} MotorWebPulseDiagnostic;
bool MotorDriver_PopWebPulseDiagnostic(MotorWebPulseDiagnostic *record);
uint32_t MotorDriver_GetWebPulseDiagnosticDropCount(void);

/* Compatibility names retained for existing application code. */
bool Motor_Init(void);
bool Motor_SetDutyLimit(float normalized_limit);
float Motor_GetDutyLimit(void);
void Motor_Enable(MotorId id, bool enable);
void Motor_EnableAll(bool enable);
void Motor_Stop(MotorId id);
void Motor_StopAll(void);
void Motor_EmergencyDisable(void);
bool Motor_SetSignedDuty(MotorId id, float command);
void Motor_Update(void);
const MotorState *Motor_GetState(MotorId id);

#endif /* MOTOR_H */
