#include "motor.h"

#include "app_config.h"
#include "fault.h"
#include "main.h"
#include "tim.h"

#include <math.h>
#include <stddef.h>

typedef struct
{
  TIM_HandleTypeDef *rpwm_timer;
  uint32_t rpwm_channel;
  TIM_HandleTypeDef *lpwm_timer;
  uint32_t lpwm_channel;
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin;
} MotorHardware;

static const MotorHardware motor_hardware[MOTOR_COUNT] =
{
  { &htim1, TIM_CHANNEL_1, &htim1, TIM_CHANNEL_2,
    MOTOR_FL_EN_GPIO_Port, MOTOR_FL_EN_Pin },
  { &htim1, TIM_CHANNEL_3, &htim1, TIM_CHANNEL_4,
    MOTOR_FR_EN_GPIO_Port, MOTOR_FR_EN_Pin },
  { &htim8, TIM_CHANNEL_1, &htim8, TIM_CHANNEL_2,
    MOTOR_RL_EN_GPIO_Port, MOTOR_RL_EN_Pin },
  { &htim10, TIM_CHANNEL_1, &htim11, TIM_CHANNEL_1,
    MOTOR_RR_EN_GPIO_Port, MOTOR_RR_EN_Pin }
};

static const MotorConfig motor_config[MOTOR_COUNT] =
{
  { MOTOR_FL_PWM_SIGN, MOTOR_FL_ENCODER_SIGN, MOTOR_MAX_DUTY_DEFAULT,
    MOTOR_FL_POSITION_MIN_COUNT, MOTOR_FL_POSITION_MAX_COUNT,
    MOTOR_FL_LIMITS_ENABLED != 0 },
  { MOTOR_FR_PWM_SIGN, MOTOR_FR_ENCODER_SIGN, MOTOR_MAX_DUTY_DEFAULT,
    MOTOR_FR_POSITION_MIN_COUNT, MOTOR_FR_POSITION_MAX_COUNT,
    MOTOR_FR_LIMITS_ENABLED != 0 },
  { MOTOR_RL_PWM_SIGN, MOTOR_RL_ENCODER_SIGN, MOTOR_MAX_DUTY_DEFAULT,
    MOTOR_RL_POSITION_MIN_COUNT, MOTOR_RL_POSITION_MAX_COUNT,
    MOTOR_RL_LIMITS_ENABLED != 0 },
  { MOTOR_RR_PWM_SIGN, MOTOR_RR_ENCODER_SIGN, MOTOR_MAX_DUTY_DEFAULT,
    MOTOR_RR_POSITION_MIN_COUNT, MOTOR_RR_POSITION_MAX_COUNT,
    MOTOR_RR_LIMITS_ENABLED != 0 }
};

static MotorState motor_states[MOTOR_COUNT];
static uint8_t reversal_guard_ticks[MOTOR_COUNT];
static float motor_duty_limit = MOTOR_MAX_DUTY_DEFAULT;
static bool pwm_started[MOTOR_COUNT];
static volatile bool response_active;
static volatile uint8_t response_mask;
static volatile uint32_t response_start_ms;
static volatile uint32_t response_duration_ms;
static volatile bool feedback_window_active;
static volatile uint32_t feedback_start_ms, feedback_duration_ms;
static volatile uint32_t feedback_heartbeat_ms, feedback_body_ms, feedback_coast_ms;
static volatile uint32_t feedback_pulses, feedback_on_ms;
static volatile MotorFeedbackStop feedback_stop;
static volatile bool web_window_active;
static volatile uint32_t web_heartbeat_ms, web_body_ms, web_command_ms, web_coast_ms;
static volatile uint8_t web_drive_mask;
static volatile bool web_coast_pending;
static volatile bool web_remote_required;
static volatile MotorFeedbackStop web_stop;
static volatile uint32_t web_pulse_start_ms, web_pulse_duration_ms, web_pulses;
static volatile bool off_cycle_window_active, off_cycle_pulse_active, off_cycle_coast_pending;
static volatile bool off_cycle_positive;
static volatile bool off_cycle_command_paused;
static volatile uint32_t off_cycle_heartbeat_ms, off_cycle_body_ms, off_cycle_command_ms;
static volatile uint32_t off_cycle_pulse_start_ms, off_cycle_coast_ms, off_cycle_wait_ms;
static volatile uint32_t off_cycle_pulse_duration_ms;
static volatile uint32_t off_cycle_pause_command_age_ms;
static volatile bool off_cycle_recovery_pending;
static volatile uint32_t off_cycle_recovery_since_ms;
static volatile uint32_t off_cycle_pulses, off_cycle_last_elapsed_ms;
static volatile MotorFeedbackStop off_cycle_stop;
static volatile bool standalone_window_active, standalone_pulse_active, standalone_coast_pending;
static volatile uint32_t standalone_heartbeat_ms, standalone_start_ms, standalone_coast_ms;
static volatile uint32_t standalone_wait_ms, standalone_last_elapsed_ms;
static volatile MotorFeedbackStop standalone_stop;
/* Conservative reserved dose: stopping early never refunds a start/duration.
 * These survive DisableAll, BeginWebControl, quiet periods and web OFF/ON. */
static uint32_t web_history_start[BODY_WEB_MAX_STARTS_IN_WINDOW];
static uint32_t web_history_duration[BODY_WEB_MAX_STARTS_IN_WINDOW];
static uint32_t web_history_next;

#define MOTOR_WEB_DIAGNOSTIC_QUEUE_SIZE 8U
static MotorWebPulseDiagnostic web_diagnostic_queue[MOTOR_WEB_DIAGNOSTIC_QUEUE_SIZE];
static volatile uint32_t web_diagnostic_head, web_diagnostic_tail, web_diagnostic_drops;
static uint32_t web_diagnostic_id;
static volatile bool web_diagnostic_active;
static MotorWebPulseDiagnostic web_diagnostic_current;

static bool MotorDriver_PwmRegisterReady(const TIM_HandleTypeDef *timer, uint32_t channel)
{
  return (timer->Instance->CR1 & TIM_CR1_CEN) != 0U &&
      (timer->Instance->CCER & (TIM_CCER_CC1E << channel)) != 0U &&
      ((timer->Instance != TIM1 && timer->Instance != TIM8) ||
       (timer->Instance->BDTR & TIM_BDTR_MOE) != 0U);
}

static void MotorDriver_WebDiagnosticSnapshot(MotorWebPulseDiagnostic *record)
{
  record->en_latch_mask = record->en_input_mask = 0U;
  record->rpwm_ready_mask = record->lpwm_ready_mask = 0U;
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    const MotorHardware *hardware = &motor_hardware[i];
    uint8_t bit = (uint8_t)(1U << i);
    if ((hardware->enable_port->ODR & hardware->enable_pin) != 0U) { record->en_latch_mask |= bit; }
    if (HAL_GPIO_ReadPin(hardware->enable_port, hardware->enable_pin) == GPIO_PIN_SET)
    { record->en_input_mask |= bit; }
    if (MotorDriver_PwmRegisterReady(hardware->rpwm_timer, hardware->rpwm_channel))
    { record->rpwm_ready_mask |= bit; }
    if (MotorDriver_PwmRegisterReady(hardware->lpwm_timer, hardware->lpwm_channel))
    { record->lpwm_ready_mask |= bit; }
    record->rpwm_compare[i] = __HAL_TIM_GET_COMPARE(hardware->rpwm_timer, hardware->rpwm_channel);
    record->lpwm_compare[i] = __HAL_TIM_GET_COMPARE(hardware->lpwm_timer, hardware->lpwm_channel);
    record->rpwm_arr[i] = __HAL_TIM_GET_AUTORELOAD(hardware->rpwm_timer);
    record->lpwm_arr[i] = __HAL_TIM_GET_AUTORELOAD(hardware->lpwm_timer);
  }
}

static void MotorDriver_WebDiagnosticPush(const MotorWebPulseDiagnostic *record)
{
  uint32_t irq_state = __get_PRIMASK();
  __disable_irq();
  uint32_t next = (web_diagnostic_head+1U) % MOTOR_WEB_DIAGNOSTIC_QUEUE_SIZE;
  if (next == web_diagnostic_tail) {
    if (web_diagnostic_drops != UINT32_MAX) { ++web_diagnostic_drops; }
  } else {
    web_diagnostic_queue[web_diagnostic_head] = *record;
    web_diagnostic_head = next;
  }
  __set_PRIMASK(irq_state);
}

bool MotorDriver_PopWebPulseDiagnostic(MotorWebPulseDiagnostic *record)
{
  if (record == NULL) { return false; }
  uint32_t irq_state = __get_PRIMASK();
  __disable_irq();
  if (web_diagnostic_tail == web_diagnostic_head) { __set_PRIMASK(irq_state); return false; }
  *record = web_diagnostic_queue[web_diagnostic_tail];
  web_diagnostic_tail = (web_diagnostic_tail+1U) % MOTOR_WEB_DIAGNOSTIC_QUEUE_SIZE;
  __set_PRIMASK(irq_state);
  return true;
}

uint32_t MotorDriver_GetWebPulseDiagnosticDropCount(void) { return web_diagnostic_drops; }

_Static_assert(BODY_WEB_MAX_STARTS_IN_WINDOW > 0U, "Web budget ring must exist");
_Static_assert(BODY_WEB_MAX_PULSE_MS >= BODY_WEB_MIN_PULSE_MS, "Invalid web pulse bounds");
_Static_assert(BODY_WEB_COAST_MS >= BODY_WEB_MAX_PULSE_MS, "Require a substantial OFF interval");
_Static_assert(MOTOR_OFF_CYCLE_PULSE_MS == 200U, "OFF cycle uses fixed 200 ms pulses");
_Static_assert(MOTOR_OFF_CYCLE_COAST_MS >= MOTOR_OFF_CYCLE_PULSE_MS, "OFF reversal needs coast");
_Static_assert(MOTOR_OFF_CYCLE_MOTOR_GAP_MS >= MOTOR_OFF_CYCLE_COAST_MS, "OFF motor gap needs coast");
_Static_assert(MOTOR_STANDALONE_PULSE_MS == 200U, "Standalone cycle uses 200 ms pulses");
_Static_assert(MOTOR_STANDALONE_GAP_MS >= 5000U, "Require five seconds between all motor actions");

static uint32_t MotorDriver_WebBudget(uint32_t now, uint32_t *starts)
{
  uint32_t total = 0U;
  *starts = 0U;
  for (unsigned i = 0U; i < BODY_WEB_MAX_STARTS_IN_WINDOW; ++i) {
    /* Expire only a full window AFTER the reserved pulse end, including wrap.
     * Using a future end timestamp directly would unsigned-underflow. */
    if (web_history_duration[i] != 0U && (uint32_t)(now-web_history_start[i]) <
        BODY_WEB_BUDGET_WINDOW_MS + web_history_duration[i]) {
      total += web_history_duration[i]; ++*starts;
    }
  }
  return total;
}

static bool MotorDriver_WebFresh(uint32_t now)
{
  return web_window_active && (uint32_t)(now - web_heartbeat_ms) <= BODY_PD_HEARTBEAT_MS &&
      (uint32_t)(now - web_body_ms) <= BODY_PD_FRESH_MS &&
      (!web_remote_required || (uint32_t)(now - web_command_ms) <= ACTIVE_COMMAND_TIMEOUT_MS);
}

static bool MotorDriver_OffCycleBodyFresh(uint32_t now)
{
  return off_cycle_window_active &&
      (uint32_t)(now-off_cycle_heartbeat_ms) <= BODY_PD_HEARTBEAT_MS &&
      (uint32_t)(now-off_cycle_body_ms) <= BODY_PD_FRESH_MS;
}

static bool MotorDriver_OffCycleFresh(uint32_t now)
{
  return MotorDriver_OffCycleBodyFresh(now) && !off_cycle_command_paused &&
      (uint32_t)(now-off_cycle_command_ms) <= ACTIVE_COMMAND_TIMEOUT_MS;
}

static bool MotorDriver_IsValidId(MotorId id)
{
  return ((uint32_t)id < (uint32_t)MOTOR_COUNT);
}

static bool MotorDriver_IsResponseMaskAllowed(uint8_t mask)
{
  return (mask == 0x01U) || (mask == 0x02U) || (mask == 0x04U) ||
      (mask == 0x08U) || (mask == 0x09U) || (mask == 0x06U);
}

static uint32_t MotorDriver_EnabledCount(void)
{
  uint32_t count = 0U;
  uint32_t index;

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (motor_states[index].enabled) { ++count; }
  }
  return count;
}

static void MotorDriver_WriteCompare(MotorId id, uint32_t rpwm, uint32_t lpwm)
{
  const MotorHardware *hardware = &motor_hardware[id];
  uint32_t rpwm_arr = __HAL_TIM_GET_AUTORELOAD(hardware->rpwm_timer);
  uint32_t lpwm_arr = __HAL_TIM_GET_AUTORELOAD(hardware->lpwm_timer);

  if (rpwm > rpwm_arr)
  {
    rpwm = rpwm_arr;
  }
  if (lpwm > lpwm_arr)
  {
    lpwm = lpwm_arr;
  }

  /* Always clear the opposite channel first; both PWM inputs are never high. */
  if (rpwm > 0U)
  {
    __HAL_TIM_SET_COMPARE(hardware->lpwm_timer, hardware->lpwm_channel, 0U);
    __HAL_TIM_SET_COMPARE(hardware->rpwm_timer, hardware->rpwm_channel, rpwm);
  }
  else if (lpwm > 0U)
  {
    __HAL_TIM_SET_COMPARE(hardware->rpwm_timer, hardware->rpwm_channel, 0U);
    __HAL_TIM_SET_COMPARE(hardware->lpwm_timer, hardware->lpwm_channel, lpwm);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(hardware->rpwm_timer, hardware->rpwm_channel, 0U);
    __HAL_TIM_SET_COMPARE(hardware->lpwm_timer, hardware->lpwm_channel, 0U);
  }

  motor_states[id].rpwm_compare = rpwm;
  motor_states[id].lpwm_compare = lpwm;
}

static uint32_t MotorDriver_CommandToCompare(TIM_HandleTypeDef *timer,
                                             float magnitude)
{
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(timer);
  float scaled;

  if (magnitude <= 0.0f)
  {
    return 0U;
  }
  if (magnitude > 1.0f)
  {
    magnitude = 1.0f;
  }

  scaled = magnitude * (float)arr;
  return (uint32_t)(scaled + 0.5f);
}

static bool MotorDriver_StartChannel(TIM_HandleTypeDef *timer, uint32_t channel)
{
  if (HAL_TIM_PWM_Start(timer, channel) != HAL_OK)
  {
    Fault_Set(FAULT_MOTOR_INIT_FAILED);
    return false;
  }
  return true;
}

bool MotorDriver_Init(void)
{
  uint32_t index;

  motor_duty_limit = MOTOR_MAX_DUTY_DEFAULT;
  response_active = false;
  response_mask = 0U;
  feedback_window_active = false;
  web_window_active = false;
  off_cycle_window_active = off_cycle_pulse_active = off_cycle_coast_pending = false;
  off_cycle_command_paused = false;
  off_cycle_pulse_duration_ms = 0U;
  off_cycle_pause_command_age_ms = 0U;
  off_cycle_recovery_pending = false; off_cycle_recovery_since_ms = 0U;
  off_cycle_stop = MOTOR_FEEDBACK_NONE;
  off_cycle_pulses = off_cycle_last_elapsed_ms = 0U;
  standalone_window_active = standalone_pulse_active = standalone_coast_pending = false;
  standalone_stop = MOTOR_FEEDBACK_NONE;
  standalone_last_elapsed_ms = 0U;
  web_stop = MOTOR_FEEDBACK_NONE;
  web_drive_mask = 0U;
  web_coast_pending = false;
  web_pulse_start_ms = web_pulse_duration_ms = web_pulses = 0U;
  web_history_next = 0U;
  web_diagnostic_head = web_diagnostic_tail = web_diagnostic_drops = 0U;
  web_diagnostic_id = 0U; web_diagnostic_active = false;
  for (index = 0U; index < BODY_WEB_MAX_STARTS_IN_WINDOW; ++index) {
    web_history_start[index] = web_history_duration[index] = 0U;
  }
  feedback_stop = MOTOR_FEEDBACK_NONE;
  feedback_pulses = feedback_on_ms = 0U;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    pwm_started[index] = false;
    motor_states[index].enabled = false;
    motor_states[index].target_command = 0.0f;
    motor_states[index].applied_command = 0.0f;
    motor_states[index].rpwm_compare = 0U;
    motor_states[index].lpwm_compare = 0U;
    reversal_guard_ticks[index] = 0U;
    HAL_GPIO_WritePin(motor_hardware[index].enable_port,
                      motor_hardware[index].enable_pin,
                      GPIO_PIN_RESET);
    MotorDriver_WriteCompare((MotorId)index, 0U, 0U);
  }
  return true;
}

bool MotorDriver_StartPwm(void)
{
  bool success = true;
  uint32_t index;

  MotorDriver_StopAll();
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    success = MotorDriver_StartPwmForMotor((MotorId)index) && success;
  }
  if (!success)
  {
    MotorDriver_DisableAll();
  }
  return success;
}

bool MotorDriver_StartPwmForMotor(MotorId id)
{
  const MotorHardware *hardware;
  bool success;

  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }

  hardware = &motor_hardware[id];
  MotorDriver_Stop(id);
  success = MotorDriver_StartChannel(hardware->rpwm_timer,
                                     hardware->rpwm_channel);
  success = MotorDriver_StartChannel(hardware->lpwm_timer,
                                     hardware->lpwm_channel) && success;
  pwm_started[id] = success;
  if (!success)
  {
    MotorDriver_Disable(id);
  }
  return success;
}

bool MotorDriver_Enable(MotorId id)
{
  if (IMU_PD_SHADOW_MODE != 0 || MOTOR_STANDALONE_CYCLE_MODE != 0)
  {
    MotorDriver_DisableAll();
    return false;
  }
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }

  if (motor_states[id].enabled)
  {
    MotorDriver_Stop(id);
    return true;
  }
  if (MotorDriver_EnabledCount() >= MOTOR_MAX_SIMULTANEOUS_DRIVE)
  {
    return false;
  }

  MotorDriver_Stop(id);
  if (!pwm_started[id] || (motor_duty_limit <= 0.0f) || Fault_HasCritical())
  {
    HAL_GPIO_WritePin(motor_hardware[id].enable_port,
                      motor_hardware[id].enable_pin,
                      GPIO_PIN_RESET);
    return false;
  }

  if (MOTOR_ENABLE_SETTLE_MS > 0U)
  {
    HAL_Delay(MOTOR_ENABLE_SETTLE_MS);
  }
  if (Fault_HasCritical()) { MotorDriver_Disable(id); return false; }
  HAL_GPIO_WritePin(motor_hardware[id].enable_port,
                    motor_hardware[id].enable_pin,
                    GPIO_PIN_SET);
  motor_states[id].enabled = true;
  return true;
}

void MotorDriver_Disable(MotorId id)
{
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return;
  }

  MotorDriver_Stop(id);
  HAL_GPIO_WritePin(motor_hardware[id].enable_port,
                    motor_hardware[id].enable_pin,
                    GPIO_PIN_RESET);
  motor_states[id].enabled = false;
}

bool MotorDriver_EnableAll(void)
{
  uint32_t index;

  if (IMU_PD_SHADOW_MODE != 0 || MOTOR_STANDALONE_CYCLE_MODE != 0)
  {
    MotorDriver_DisableAll();
    return false;
  }

  if (MOTOR_MAX_SIMULTANEOUS_DRIVE < (uint32_t)MOTOR_COUNT)
  {
    MotorDriver_DisableAll();
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }

  if ((motor_duty_limit <= 0.0f) || Fault_HasCritical())
  {
    MotorDriver_DisableAll();
    return false;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (!pwm_started[index])
    {
      MotorDriver_DisableAll();
      return false;
    }
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    MotorDriver_Stop((MotorId)index);
  }
  if (MOTOR_ENABLE_SETTLE_MS > 0U)
  {
    HAL_Delay(MOTOR_ENABLE_SETTLE_MS);
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    HAL_GPIO_WritePin(motor_hardware[index].enable_port,
                      motor_hardware[index].enable_pin,
                      GPIO_PIN_SET);
    motor_states[index].enabled = true;
  }
  return true;
}

static void MotorDriver_CoastOutputs(MotorWebPulseReason reason)
{
  uint32_t index;
  MotorWebPulseDiagnostic ended = {0};
  uint32_t irq_state = __get_PRIMASK();
  __disable_irq();
  bool record_end = web_diagnostic_active;
  bool off_cycle_end = off_cycle_pulse_active;
  bool standalone_end = standalone_pulse_active;
  if (record_end) { ended = web_diagnostic_current; web_diagnostic_active = false; }
  off_cycle_pulse_active = false; /* Revoke before hardware writes. */
  standalone_pulse_active = false;
  __set_PRIMASK(irq_state);

  response_active = false; /* Revoke before touching hardware; never resume. */
  response_mask = 0U;
  web_drive_mask = 0U;
  web_pulse_duration_ms = 0U;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    motor_states[index].enabled = false;
    motor_states[index].target_command = motor_states[index].applied_command = 0.0f;
    reversal_guard_ticks[index] = 0U;
    HAL_GPIO_WritePin(motor_hardware[index].enable_port,
        motor_hardware[index].enable_pin, GPIO_PIN_RESET);
    MotorDriver_WriteCompare((MotorId)index, 0U, 0U);
  }
  if (off_cycle_end) {
    off_cycle_coast_ms = HAL_GetTick(); /* Gap starts AFTER actual output-off writes. */
    off_cycle_last_elapsed_ms = off_cycle_coast_ms-off_cycle_pulse_start_ms;
    off_cycle_wait_ms = off_cycle_positive ? MOTOR_OFF_CYCLE_COAST_MS : MOTOR_OFF_CYCLE_MOTOR_GAP_MS;
    off_cycle_coast_pending = true;
    /* ON cannot immediately reverse an interrupted OFF-test pulse. Its own
     * rolling PD reservations remain intact and are NOT reset or enlarged. */
    web_coast_ms = off_cycle_coast_ms; web_coast_pending = true;
  }
  if (standalone_end) {
    standalone_coast_ms = HAL_GetTick(); /* Gap starts only after actual OFF writes. */
    standalone_last_elapsed_ms = standalone_coast_ms-standalone_start_ms;
    standalone_wait_ms = MOTOR_STANDALONE_GAP_MS;
    standalone_coast_pending = true;
  }
  if (record_end) {
    /* Timestamp AFTER coast writes. Stop hardware first; never format in IRQ.
     * Tick resolution is 1 ms, not an oscilloscope measurement. */
    ended.time_ms = HAL_GetTick();
    ended.elapsed_ms = (uint32_t)(ended.time_ms-ended.start_ms);
    ended.reason = reason;
    MotorDriver_WebDiagnosticSnapshot(&ended);
    MotorDriver_WebDiagnosticPush(&ended);
  }
}

void MotorDriver_DisableAll(void)
{
  if (standalone_window_active) { standalone_stop = MOTOR_FEEDBACK_EXTERNAL_STOP; }
  standalone_window_active = false;
  if (off_cycle_window_active) { off_cycle_stop = MOTOR_FEEDBACK_EXTERNAL_STOP; }
  off_cycle_window_active = false;
  off_cycle_command_paused = false;
  off_cycle_recovery_pending = false;
  if (web_drive_mask != 0U) { web_coast_ms = HAL_GetTick(); web_coast_pending = true; }
  if (web_window_active) { web_stop = MOTOR_FEEDBACK_EXTERNAL_STOP; }
  web_window_active = false;
  if (feedback_window_active) { feedback_stop = MOTOR_FEEDBACK_EXTERNAL_STOP; }
  feedback_window_active = false; /* Any general stop revokes the WHOLE trial. */
  MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_EXTERNAL_STOP);
}

bool MotorDriver_SetDuty(MotorId id, float signed_duty)
{
  float limit;

  if (IMU_PD_SHADOW_MODE != 0 || MOTOR_STANDALONE_CYCLE_MODE != 0)
  {
    MotorDriver_DisableAll();
    return false;
  }

  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }
  if (!isfinite(signed_duty))
  {
    MotorDriver_Stop(id);
    Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
    return false;
  }
  if (!motor_states[id].enabled)
  {
    motor_states[id].target_command = 0.0f;
    return false;
  }

  limit = motor_config[id].max_duty;
  if (motor_duty_limit < limit)
  {
    limit = motor_duty_limit;
  }
  if (signed_duty > limit)
  {
    signed_duty = limit;
  }
  else if (signed_duty < -limit)
  {
    signed_duty = -limit;
  }
  motor_states[id].target_command =
      signed_duty * (float)motor_config[id].pwm_sign;
  return true;
}

void MotorDriver_Stop(MotorId id)
{
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return;
  }

  if (standalone_window_active || web_window_active || off_cycle_window_active || feedback_window_active ||
      (response_active && ((response_mask & (1U << (uint32_t)id)) != 0U)))
  {
    MotorDriver_DisableAll();
    return;
  }
  motor_states[id].target_command = 0.0f;
  motor_states[id].applied_command = 0.0f;
  reversal_guard_ticks[id] = 0U;
  MotorDriver_WriteCompare(id, 0U, 0U);
}

void MotorDriver_StopAll(void)
{
  uint32_t index;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    MotorDriver_Stop((MotorId)index);
  }
}

bool MotorDriver_IsEnabled(MotorId id)
{
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }
  return motor_states[id].enabled;
}

bool MotorDriver_AreAllDisabled(void)
{
  uint32_t index;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (motor_states[index].enabled)
    {
      return false;
    }
  }
  return true;
}

uint32_t MotorDriver_ResponseBlockingFaults(void)
{
  /* The global critical mask and latched fault are deliberately NOT changed. */
  return Fault_GetFlags() &
      ((FAULT_CRITICAL_MASK & ~(uint32_t)FAULT_ENCODER_DELTA_EXCEEDED) |
       FAULT_UART2_ERROR | FAULT_DEBUG_UART_ERROR | FAULT_DEBUG_RX_OVERFLOW);
}

bool MotorDriver_IsResponsePulseActive(void)
{
  return response_active;
}

void MotorDriver_ResponseSafetyTick(uint32_t now_ms)
{
  if (standalone_window_active &&
      ((uint32_t)(now_ms-standalone_heartbeat_ms) > MOTOR_STANDALONE_HEARTBEAT_MS ||
       MotorDriver_StandaloneBlockingFaults() != 0U)) {
    standalone_stop = MotorDriver_StandaloneBlockingFaults() != 0U ? MOTOR_FEEDBACK_FAULT : MOTOR_FEEDBACK_STALE;
    standalone_window_active = false;
    MotorDriver_CoastOutputs(standalone_stop == MOTOR_FEEDBACK_FAULT ? MOTOR_WEB_PULSE_FAULT : MOTOR_WEB_PULSE_STALE);
  }
  if (standalone_window_active && standalone_pulse_active &&
      (uint32_t)(now_ms-standalone_start_ms) >= MOTOR_STANDALONE_PULSE_MS) {
    MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_DEADLINE);
  }
  if (off_cycle_window_active &&
      (!MotorDriver_OffCycleBodyFresh(now_ms) || MotorDriver_ResponseBlockingFaults() != 0U)) {
    off_cycle_stop = MotorDriver_ResponseBlockingFaults() != 0U ? MOTOR_FEEDBACK_FAULT : MOTOR_FEEDBACK_STALE;
    off_cycle_window_active = false;
    off_cycle_command_paused = false;
    off_cycle_recovery_pending = false;
    MotorDriver_CoastOutputs(off_cycle_stop == MOTOR_FEEDBACK_FAULT ?
        MOTOR_WEB_PULSE_FAULT : MOTOR_WEB_PULSE_STALE);
  }
  if (off_cycle_window_active &&
      (uint32_t)(now_ms-off_cycle_command_ms) > ACTIVE_COMMAND_TIMEOUT_MS) {
    /* Reset qualification even when a second short gap is hidden by a newer
     * frame before foreground runs. IRQ never enables or resumes output. */
    off_cycle_recovery_pending = false;
    if (!off_cycle_command_paused) {
      off_cycle_command_paused = true;
      off_cycle_stop = MOTOR_FEEDBACK_COMMAND_PAUSE;
      off_cycle_pause_command_age_ms = now_ms-off_cycle_command_ms;
      MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_STALE); /* PWM OFF; owner reserved. */
    }
  }
  if (off_cycle_window_active && off_cycle_pulse_active &&
      (uint32_t)(now_ms-off_cycle_pulse_start_ms) >= off_cycle_pulse_duration_ms) {
    MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_DEADLINE); /* Session stays armed, PWM does not. */
  }
  if (web_window_active &&
      (!MotorDriver_WebFresh(now_ms) || MotorDriver_ResponseBlockingFaults() != 0U))
  {
    web_stop = MotorDriver_ResponseBlockingFaults() != 0U ? MOTOR_FEEDBACK_FAULT : MOTOR_FEEDBACK_STALE;
    web_window_active = false;
    if (web_drive_mask != 0U) { web_coast_ms = now_ms; web_coast_pending = true; }
    MotorDriver_CoastOutputs(web_stop == MOTOR_FEEDBACK_FAULT ?
        MOTOR_WEB_PULSE_FAULT : MOTOR_WEB_PULSE_STALE);
  }
  if (web_window_active && web_drive_mask != 0U &&
      (uint32_t)(now_ms-web_pulse_start_ms) >= web_pulse_duration_ms) {
    web_coast_ms = now_ms; web_coast_pending = true;
    MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_DEADLINE); /* Session remains armed; output does NOT. */
  }
  if (feedback_window_active)
  {
    MotorFeedbackStop reason = MOTOR_FEEDBACK_NONE;
    if (MotorDriver_ResponseBlockingFaults() != 0U) { reason = MOTOR_FEEDBACK_FAULT; }
    else if ((uint32_t)(now_ms - feedback_start_ms) >= feedback_duration_ms)
    { reason = MOTOR_FEEDBACK_DEADLINE; }
    else if ((uint32_t)(now_ms - feedback_heartbeat_ms) > BODY_PD_HEARTBEAT_MS ||
             (uint32_t)(now_ms - feedback_body_ms) > BODY_PD_FRESH_MS)
    { reason = MOTOR_FEEDBACK_STALE; }
    if (reason != MOTOR_FEEDBACK_NONE)
    {
      feedback_stop = reason;
      feedback_window_active = false;
      MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_EXTERNAL_STOP);
    }
  }
  if (response_active &&
      (((uint32_t)(now_ms - response_start_ms) >= response_duration_ms) ||
       (MotorDriver_ResponseBlockingFaults() != 0U)))
  {
    if (MotorDriver_ResponseBlockingFaults() != 0U) { MotorDriver_DisableAll(); }
    else {
      feedback_coast_ms = now_ms;
      MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_EXTERNAL_STOP); /* Whole-trial deadline/budget stays armed. */
    }
  }
}

static bool MotorDriver_StartPulseMask(uint8_t mask, float signed_duty, uint32_t ms,
                                      bool feedback)
{
  uint32_t irq_state, index, selected_count = 0U;
  bool accepted;
  if ((MOTOR_RESPONSE_TEST_MODE == 0) || (COMMISSIONING_MODE == 0) ||
      (IMU_PD_SHADOW_MODE == 0) || !MotorDriver_IsResponseMaskAllowed(mask) ||
      !isfinite(signed_duty) || (signed_duty == 0.0f) ||
      (fabsf(signed_duty) > MOTOR_RESPONSE_MAX_DUTY) ||
      (fabsf(signed_duty) > motor_duty_limit) ||
      (ms < 20U) || (ms > MOTOR_RESPONSE_MAX_PULSE_MS) ||
      (!feedback && feedback_window_active) ||
      web_window_active || off_cycle_window_active ||
      (feedback && ((BODY_PD_TEST_MODE == 0) || !feedback_window_active ||
        (mask != 9U && mask != 6U) || ms > BODY_PD_MAX_PULSE_MS ||
        feedback_pulses >= BODY_PD_MAX_PULSES ||
        ms > BODY_PD_MAX_ON_MS - feedback_on_ms ||
        (feedback_pulses > 0U &&
         (uint32_t)(HAL_GetTick() - feedback_coast_ms) < BODY_PD_COAST_MS))) ||
      (__get_PRIMASK() != 0U) || /* Deadline needs enabled interrupts. */
      response_active || !MotorDriver_AreAllDisabled() ||
      (MotorDriver_ResponseBlockingFaults() != 0U))
  {
    return false;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if ((mask & (1U << index)) == 0U) { continue; }
    ++selected_count;
    if (!pwm_started[index] ||
        (fabsf(signed_duty) > motor_config[index].max_duty)) { return false; }
  }
  if (selected_count > MOTOR_MAX_SIMULTANEOUS_DRIVE) { return false; }
  /* Arm the IRQ deadline BEFORE enabling either EN or PWM. */
  irq_state = __get_PRIMASK();
  __disable_irq();
  /* Recheck the whole-trial owner after taking the IRQ lock. A stop/deadline
   * during validation cannot acquire a new pulse or silently renew a session. */
  if ((feedback && (!feedback_window_active ||
        (uint32_t)(HAL_GetTick() - feedback_start_ms) >= feedback_duration_ms ||
        (uint32_t)(HAL_GetTick() - feedback_heartbeat_ms) > BODY_PD_HEARTBEAT_MS ||
        (uint32_t)(HAL_GetTick() - feedback_body_ms) > BODY_PD_FRESH_MS)) ||
      (!feedback && feedback_window_active) || web_window_active || off_cycle_window_active)
  { __set_PRIMASK(irq_state); return false; }
  response_mask = mask;
  response_start_ms = HAL_GetTick();
  response_duration_ms = ms;
  response_active = true;
  if (feedback) { ++feedback_pulses; feedback_on_ms += ms; }
  __set_PRIMASK(irq_state);
  if (MOTOR_ENABLE_SETTLE_MS > 0U) { HAL_Delay(MOTOR_ENABLE_SETTLE_MS); }
  /* The deadline/stop IRQ may have revoked the lease during preparation. */
  irq_state = __get_PRIMASK();
  __disable_irq();
  accepted = response_active && (response_mask == mask) &&
      ((uint32_t)(HAL_GetTick() - response_start_ms) < response_duration_ms) &&
      (MotorDriver_ResponseBlockingFaults() == 0U) &&
      (!feedback || (feedback_window_active &&
        (uint32_t)(HAL_GetTick() - feedback_start_ms) < feedback_duration_ms &&
        (uint32_t)(HAL_GetTick() - feedback_heartbeat_ms) <= BODY_PD_HEARTBEAT_MS &&
        (uint32_t)(HAL_GetTick() - feedback_body_ms) <= BODY_PD_FRESH_MS));
  if (accepted)
  {
    for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
    {
      uint32_t compare;
      float target;
      if ((mask & (1U << index)) == 0U) { continue; }
      target = signed_duty * (float)motor_config[index].pwm_sign;
      compare = MotorDriver_CommandToCompare(target > 0.0f ?
          motor_hardware[index].rpwm_timer : motor_hardware[index].lpwm_timer,
          fabsf(target));
      HAL_GPIO_WritePin(motor_hardware[index].enable_port,
                        motor_hardware[index].enable_pin, GPIO_PIN_SET);
      motor_states[index].enabled = true;
      motor_states[index].target_command = target;
      MotorDriver_WriteCompare((MotorId)index,
                              target > 0.0f ? compare : 0U,
                              target < 0.0f ? compare : 0U);
      motor_states[index].applied_command = target;
    }
  }
  else { MotorDriver_DisableAll(); }
  __set_PRIMASK(irq_state);
  return accepted;
}

bool MotorDriver_StartResponsePulseMask(uint8_t mask, float signed_duty, uint32_t ms)
{ return MotorDriver_StartPulseMask(mask, signed_duty, ms, false); }

bool MotorDriver_BeginFeedbackWindow(uint32_t ms, uint32_t body_sample_ms)
{
#if BODY_PD_TEST_MODE == 0
  (void)ms; (void)body_sample_ms;
  return false;
#else
  uint32_t now = HAL_GetTick(), irq_state;
  if (BODY_PD_TEST_MODE == 0 || MOTOR_RESPONSE_TEST_MODE == 0 ||
      COMMISSIONING_MODE == 0 || IMU_PD_SHADOW_MODE == 0 ||
      ms < BODY_PD_MAX_PULSE_MS || ms > BODY_PD_MAX_RUN_MS ||
      web_window_active || off_cycle_window_active || feedback_window_active || response_active || !MotorDriver_AreAllDisabled() ||
      MotorDriver_ResponseBlockingFaults() != 0U || __get_PRIMASK() != 0U ||
      (uint32_t)(now - body_sample_ms) > BODY_PD_FRESH_MS) { return false; }
  irq_state = __get_PRIMASK();
  __disable_irq();
  feedback_start_ms = feedback_heartbeat_ms = HAL_GetTick();
  feedback_body_ms = body_sample_ms;
  feedback_duration_ms = ms;
  feedback_pulses = feedback_on_ms = 0U;
  feedback_stop = MOTOR_FEEDBACK_NONE;
  feedback_window_active = true;
  __set_PRIMASK(irq_state);
  return true;
#endif
}

bool MotorDriver_FeedbackHeartbeat(uint32_t body_sample_ms)
{
  uint32_t now = HAL_GetTick(), irq_state;
  MotorDriver_ResponseSafetyTick(now); /* An expired lease can never be renewed. */
  if (!feedback_window_active || (uint32_t)(now - body_sample_ms) > BODY_PD_FRESH_MS)
  { return false; }
  irq_state = __get_PRIMASK();
  __disable_irq();
  if (!feedback_window_active) { __set_PRIMASK(irq_state); return false; }
  feedback_heartbeat_ms = HAL_GetTick();
  feedback_body_ms = body_sample_ms;
  __set_PRIMASK(irq_state);
  return true;
}

bool MotorDriver_StartFeedbackPulseMask(uint8_t mask, float duty, uint32_t ms)
{ return MotorDriver_StartPulseMask(mask, duty, ms, true); }

void MotorDriver_FeedbackCoastPulse(void)
{
  feedback_coast_ms = HAL_GetTick();
  MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_EXTERNAL_STOP);
}

bool MotorDriver_IsFeedbackWindowActive(void) { return feedback_window_active; }
uint32_t MotorDriver_GetFeedbackPulseCount(void) { return feedback_pulses; }
uint32_t MotorDriver_GetFeedbackOnBudgetMs(void) { return feedback_on_ms; }
MotorFeedbackStop MotorDriver_GetFeedbackStopReason(void) { return feedback_stop; }

bool MotorDriver_BeginWebControl(uint32_t body_ms, uint32_t command_ms, bool remote_required)
{
#if BODY_WEB_PD_MODE == 0
  (void)body_ms; (void)command_ms; (void)remote_required; return false;
#else
  uint32_t now = HAL_GetTick(), irq_state;
  if (web_window_active || off_cycle_window_active || feedback_window_active || response_active ||
      !MotorDriver_AreAllDisabled() || MotorDriver_ResponseBlockingFaults() != 0U ||
      motor_duty_limit < BODY_WEB_MAX_DUTY || __get_PRIMASK() != 0U ||
      (uint32_t)(now - body_ms) > BODY_PD_FRESH_MS ||
      (remote_required && (uint32_t)(now - command_ms) > ACTIVE_COMMAND_TIMEOUT_MS)) { return false; }
  irq_state = __get_PRIMASK(); __disable_irq();
  web_heartbeat_ms = HAL_GetTick(); web_body_ms = body_ms; web_command_ms = command_ms;
  web_drive_mask = 0U; web_pulse_duration_ms = web_pulses = 0U;
  /* Do NOT clear the rest timer or rolling budget on a new owner. */
  web_remote_required = remote_required;
  web_stop = MOTOR_FEEDBACK_NONE; web_window_active = true;
  __set_PRIMASK(irq_state); return true;
#endif
}

bool MotorDriver_WebHeartbeat(uint32_t body_ms, uint32_t command_ms, bool remote_required)
{
  uint32_t now = HAL_GetTick(), irq_state;
  MotorDriver_ResponseSafetyTick(now);
  if (!web_window_active || (uint32_t)(now - body_ms) > BODY_PD_FRESH_MS ||
      (remote_required && (uint32_t)(now - command_ms) > ACTIVE_COMMAND_TIMEOUT_MS) ||
      (web_remote_required && !remote_required)) { return false; }
  irq_state = __get_PRIMASK(); __disable_irq();
  if (!web_window_active) { __set_PRIMASK(irq_state); return false; }
  web_heartbeat_ms = HAL_GetTick(); web_body_ms = body_ms; web_command_ms = command_ms;
  web_remote_required = remote_required; /* AUTO -> WEB allowed, WEB -> AUTO requires reboot. */
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_ApplyWebOutput(uint8_t mask, float duty, uint32_t pulse_ms)
{
  uint32_t irq_state, now, starts, reserved;
  bool same_direction = true;
  if (BODY_WEB_PD_MODE == 0 || !isfinite(duty) ||
      (mask != 0U && mask != 6U && mask != 9U) ||
      (mask == 0U ? (duty != 0.0f || pulse_ms != 0U) :
        (fabsf(duty) != BODY_WEB_PULSE_DUTY || pulse_ms < BODY_WEB_MIN_PULSE_MS ||
         pulse_ms > BODY_WEB_MAX_PULSE_MS)) ||
      fabsf(duty) > BODY_WEB_MAX_DUTY || fabsf(duty) > motor_duty_limit ||
      __get_PRIMASK() != 0U) { return false; }
  irq_state = __get_PRIMASK(); __disable_irq();
  now = HAL_GetTick();
  MotorDriver_ResponseSafetyTick(now);
  if (!MotorDriver_WebFresh(now) || off_cycle_window_active || response_active || feedback_window_active ||
      MotorDriver_ResponseBlockingFaults() != 0U) { __set_PRIMASK(irq_state); return false; }
  if (mask == 0U) {
    if (web_drive_mask != 0U) {
      MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_ZERO_DEMAND); web_coast_ms = now; web_coast_pending = true;
    }
    __set_PRIMASK(irq_state); return true;
  }
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    if ((mask & (1U << i)) == 0U) { continue; }
    if (!pwm_started[i] || fabsf(duty) > motor_config[i].max_duty) {
      __set_PRIMASK(irq_state); return false;
    }
    if (duty * (float)motor_config[i].pwm_sign * motor_states[i].applied_command <= 0.0f)
    { same_direction = false; }
  }
  if (web_drive_mask != 0U && (mask != web_drive_mask || !same_direction)) {
    MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_OUTPUT_CHANGE); web_coast_ms = now; web_coast_pending = true;
    __set_PRIMASK(irq_state); return true; /* Pending demand, never brake/reverse live. */
  }
  if (web_drive_mask != 0U) {
    __set_PRIMASK(irq_state); return true; /* Same demand cannot renew or grow a pulse. */
  }
  if (web_drive_mask == 0U) {
    if (web_coast_pending && (uint32_t)(now-web_coast_ms) < BODY_WEB_COAST_MS) {
      __set_PRIMASK(irq_state); return true;
    }
    __set_PRIMASK(irq_state);
    if (MOTOR_ENABLE_SETTLE_MS > 0U) { HAL_Delay(MOTOR_ENABLE_SETTLE_MS); }
    irq_state = __get_PRIMASK(); __disable_irq();
    /* OFF/stop/stale IRQ during preparation can never be followed by PWM. */
    now = HAL_GetTick();
    if (!MotorDriver_WebFresh(now) || MotorDriver_ResponseBlockingFaults() != 0U ||
        !MotorDriver_AreAllDisabled() || off_cycle_window_active || response_active || feedback_window_active) {
      __set_PRIMASK(irq_state); return false;
    }
  }
  reserved = MotorDriver_WebBudget(now, &starts);
  if (starts >= BODY_WEB_MAX_STARTS_IN_WINDOW ||
      reserved + pulse_ms > BODY_WEB_MAX_ON_IN_WINDOW_MS) {
    web_stop = MOTOR_FEEDBACK_DRIVE_BUDGET; web_window_active = false;
    MotorDriver_CoastOutputs(MOTOR_WEB_PULSE_DRIVE_BUDGET); __set_PRIMASK(irq_state); return false;
  }
  web_history_start[web_history_next] = now;
  web_history_duration[web_history_next] = pulse_ms;
  web_history_next = (web_history_next+1U) % BODY_WEB_MAX_STARTS_IN_WINDOW;
  ++web_pulses;
  web_pulse_start_ms = now; web_pulse_duration_ms = pulse_ms;
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    if ((mask & (1U << i)) == 0U) { continue; }
    float target = duty * (float)motor_config[i].pwm_sign;
    uint32_t compare = MotorDriver_CommandToCompare(target > 0.0f ?
        motor_hardware[i].rpwm_timer : motor_hardware[i].lpwm_timer, fabsf(target));
    HAL_GPIO_WritePin(motor_hardware[i].enable_port, motor_hardware[i].enable_pin, GPIO_PIN_SET);
    motor_states[i].enabled = true;
    MotorDriver_WriteCompare((MotorId)i, target > 0.0f ? compare : 0U, target < 0.0f ? compare : 0U);
    motor_states[i].target_command = motor_states[i].applied_command = target;
  }
  web_drive_mask = mask; web_coast_pending = false;
  web_diagnostic_current = (MotorWebPulseDiagnostic){0};
  web_diagnostic_current.pulse_id = ++web_diagnostic_id;
  web_diagnostic_current.start_ms = now;
  web_diagnostic_current.time_ms = HAL_GetTick();
  web_diagnostic_current.requested_ms = pulse_ms;
  web_diagnostic_current.mask = mask;
  web_diagnostic_current.duty_permille = (int32_t)(duty*1000.0f);
  web_diagnostic_current.reason = MOTOR_WEB_PULSE_START;
  MotorDriver_WebDiagnosticSnapshot(&web_diagnostic_current);
  web_diagnostic_active = true;
  MotorDriver_WebDiagnosticPush(&web_diagnostic_current);
  __set_PRIMASK(irq_state); return true; /* IRQ expires this dose even if the task stalls. */
}

bool MotorDriver_IsWebControlActive(void) { return web_window_active; }
bool MotorDriver_IsWebOutputActive(void) { return web_window_active && web_drive_mask != 0U; }
MotorFeedbackStop MotorDriver_GetWebStopReason(void) { return web_stop; }
uint32_t MotorDriver_GetWebPulseCount(void) { return web_pulses; }
uint32_t MotorDriver_GetWebWindowOnMs(void)
{
  uint32_t starts;
  return MotorDriver_WebBudget(HAL_GetTick(), &starts);
}
uint32_t MotorDriver_GetWebWindowStarts(void)
{
  uint32_t starts;
  (void)MotorDriver_WebBudget(HAL_GetTick(), &starts); return starts;
}
uint32_t MotorDriver_GetWebRestRemainingMs(void)
{
  uint32_t elapsed = HAL_GetTick()-web_coast_ms;
  return web_coast_pending && elapsed < BODY_WEB_COAST_MS ? BODY_WEB_COAST_MS-elapsed : 0U;
}

bool MotorDriver_BeginOffCycle(uint32_t body_ms, uint32_t command_ms)
{
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0) { return false; }
  uint32_t irq_state = __get_PRIMASK();
  if (irq_state != 0U) { return false; }
  __disable_irq();
  uint32_t now = HAL_GetTick();
  if (off_cycle_window_active || web_window_active || feedback_window_active || response_active ||
      !MotorDriver_AreAllDisabled() || MotorDriver_ResponseBlockingFaults() != 0U ||
      motor_duty_limit < MOTOR_OFF_CYCLE_DUTY ||
      (uint32_t)(now-body_ms) > BODY_PD_FRESH_MS ||
      (uint32_t)(now-command_ms) > ACTIVE_COMMAND_TIMEOUT_MS) {
    __set_PRIMASK(irq_state); return false;
  }
  off_cycle_heartbeat_ms = now; off_cycle_body_ms = body_ms; off_cycle_command_ms = command_ms;
  off_cycle_pulses = off_cycle_last_elapsed_ms = 0U;
  if (!off_cycle_coast_pending) {
    off_cycle_coast_ms = now; off_cycle_wait_ms = MOTOR_OFF_CYCLE_COAST_MS;
    off_cycle_coast_pending = true; /* First pulse also has an idle admission interval. */
  }
  off_cycle_stop = MOTOR_FEEDBACK_NONE;
  off_cycle_command_paused = false;
  off_cycle_pause_command_age_ms = 0U;
  off_cycle_recovery_pending = false;
  off_cycle_window_active = true;
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_OffCycleHeartbeat(uint32_t body_ms, uint32_t command_ms)
{
  MotorDriver_ResponseSafetyTick(HAL_GetTick()); /* Never renew a hard-revoked owner. */
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  uint32_t now = HAL_GetTick();
  if (!MotorDriver_OffCycleBodyFresh(now) ||
      (uint32_t)(now-body_ms) > BODY_PD_FRESH_MS) {
    __set_PRIMASK(irq_state); return false;
  }
  off_cycle_heartbeat_ms = now; off_cycle_body_ms = body_ms; off_cycle_command_ms = command_ms;
  if (off_cycle_command_paused) {
    if ((uint32_t)(now-command_ms) > ACTIVE_COMMAND_TIMEOUT_MS) { off_cycle_recovery_pending = false; }
    else if (!off_cycle_recovery_pending) {
      off_cycle_recovery_pending = true; off_cycle_recovery_since_ms = now;
    }
  }
  __set_PRIMASK(irq_state);
  /* The copied command may already be stale although the previous driver
   * timestamp was fresh. Coast now, not one IRQ later. */
  MotorDriver_ResponseSafetyTick(HAL_GetTick());
  return off_cycle_window_active;
}

uint32_t MotorDriver_GetOffCycleRestRemainingMs(void)
{
  uint32_t elapsed = HAL_GetTick()-off_cycle_coast_ms;
  uint32_t remaining = off_cycle_coast_pending && elapsed < off_cycle_wait_ms ? off_cycle_wait_ms-elapsed : 0U;
  uint32_t web_remaining = MotorDriver_GetWebRestRemainingMs();
  return remaining > web_remaining ? remaining : web_remaining;
}

bool MotorDriver_ResumeOffCycle(void)
{
  if (__get_PRIMASK() != 0U) { return false; }
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  uint32_t now = HAL_GetTick();
  if (!MotorDriver_OffCycleBodyFresh(now) || !off_cycle_command_paused ||
      off_cycle_stop != MOTOR_FEEDBACK_COMMAND_PAUSE ||
      (uint32_t)(now-off_cycle_command_ms) > ACTIVE_COMMAND_TIMEOUT_MS ||
      !off_cycle_recovery_pending ||
      (uint32_t)(now-off_cycle_recovery_since_ms) < MOTOR_OFF_CYCLE_RECOVERY_MS ||
      MotorDriver_ResponseBlockingFaults() != 0U ||
      !MotorDriver_AreAllDisabled() || MotorDriver_GetOffCycleRestRemainingMs() != 0U) {
    __set_PRIMASK(irq_state); return false;
  }
  off_cycle_command_paused = false; off_cycle_stop = MOTOR_FEEDBACK_NONE;
  off_cycle_recovery_pending = false;
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_StartOffCyclePulse(MotorId id, bool positive)
{ return MotorDriver_StartOffCyclePulseMs(id, positive, MOTOR_OFF_CYCLE_PULSE_MS); }

bool MotorDriver_StartOffCyclePulseMs(MotorId id, bool positive, uint32_t remaining_ms)
{
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0 || !MotorDriver_IsValidId(id) ||
      remaining_ms == 0U || remaining_ms > MOTOR_OFF_CYCLE_PULSE_MS ||
      __get_PRIMASK() != 0U || !pwm_started[id] ||
      MOTOR_OFF_CYCLE_DUTY > motor_config[id].max_duty ||
      MOTOR_OFF_CYCLE_DUTY > motor_duty_limit ||
      off_cycle_pulse_active || MotorDriver_GetOffCycleRestRemainingMs() != 0U) { return false; }
  if (MOTOR_ENABLE_SETTLE_MS > 0U) { HAL_Delay(MOTOR_ENABLE_SETTLE_MS); }
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  uint32_t now = HAL_GetTick();
  if (!MotorDriver_OffCycleFresh(now) || off_cycle_pulse_active || web_window_active ||
      feedback_window_active || response_active || !MotorDriver_AreAllDisabled() ||
      MotorDriver_ResponseBlockingFaults() != 0U || MOTOR_OFF_CYCLE_DUTY > motor_duty_limit ||
      MotorDriver_GetOffCycleRestRemainingMs() != 0U) {
    __set_PRIMASK(irq_state); return false;
  }
  /* Fixed deadline is armed BEFORE EN/PWM, and is never updated by heartbeat. */
  off_cycle_pulse_start_ms = now; off_cycle_positive = positive;
  off_cycle_pulse_duration_ms = remaining_ms;
  off_cycle_pulse_active = true; off_cycle_coast_pending = false;
  if (off_cycle_pulses != UINT32_MAX) { ++off_cycle_pulses; }
  float duty = (positive ? MOTOR_OFF_CYCLE_DUTY : -MOTOR_OFF_CYCLE_DUTY) * (float)motor_config[id].pwm_sign;
  const MotorHardware *hardware = &motor_hardware[id];
  uint32_t compare = MotorDriver_CommandToCompare(duty > 0.0f ? hardware->rpwm_timer : hardware->lpwm_timer, fabsf(duty));
  HAL_GPIO_WritePin(hardware->enable_port, hardware->enable_pin, GPIO_PIN_SET);
  motor_states[id].enabled = true;
  MotorDriver_WriteCompare(id, duty > 0.0f ? compare : 0U, duty < 0.0f ? compare : 0U);
  motor_states[id].target_command = motor_states[id].applied_command = duty;
  web_diagnostic_current = (MotorWebPulseDiagnostic){0};
  web_diagnostic_current.off_cycle = true;
  web_diagnostic_current.pulse_id = ++web_diagnostic_id;
  web_diagnostic_current.start_ms = now;
  web_diagnostic_current.time_ms = HAL_GetTick();
  web_diagnostic_current.requested_ms = remaining_ms;
  web_diagnostic_current.mask = (uint8_t)(1U << (unsigned)id);
  web_diagnostic_current.duty_permille = positive ? (int32_t)(MOTOR_OFF_CYCLE_DUTY*1000.0f) : -(int32_t)(MOTOR_OFF_CYCLE_DUTY*1000.0f);
  web_diagnostic_current.reason = MOTOR_WEB_PULSE_START;
  MotorDriver_WebDiagnosticSnapshot(&web_diagnostic_current);
  web_diagnostic_active = true;
  MotorDriver_WebDiagnosticPush(&web_diagnostic_current);
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_IsOffCycleActive(void) { return off_cycle_window_active; }
bool MotorDriver_IsOffCycleOutputActive(void) { return off_cycle_window_active && off_cycle_pulse_active; }
bool MotorDriver_IsOffCyclePaused(void) { return off_cycle_window_active && off_cycle_command_paused; }
MotorFeedbackStop MotorDriver_GetOffCycleStopReason(void) { return off_cycle_stop; }
uint32_t MotorDriver_GetOffCyclePulseCount(void) { return off_cycle_pulses; }
uint32_t MotorDriver_GetOffCycleLastElapsedMs(void) { return off_cycle_last_elapsed_ms; }
uint32_t MotorDriver_GetOffCyclePauseCommandAgeMs(void) { return off_cycle_pause_command_age_ms; }
uint32_t MotorDriver_GetOffCycleRecoveryMs(void)
{
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = off_cycle_command_paused && off_cycle_recovery_pending &&
      MotorDriver_OffCycleBodyFresh(now) && (uint32_t)(now-off_cycle_command_ms) <= ACTIVE_COMMAND_TIMEOUT_MS ?
      now-off_cycle_recovery_since_ms : 0U;
  __set_PRIMASK(irq_state); return elapsed;
}

bool MotorDriver_StartResponsePulse(MotorId id, float signed_duty, uint32_t ms)
{
  if (!MotorDriver_IsValidId(id)) { return false; }
  return MotorDriver_StartResponsePulseMask(
      (uint8_t)(1U << (uint32_t)id), signed_duty, ms);
}

uint32_t MotorDriver_StandaloneBlockingFaults(void)
{
  /* No IMU/encoder/command control runs in the standalone profile. UART TX
   * failures are report-only; lost RX bytes could hide a TTL stop, so latch OFF. */
  return Fault_GetFlags() & (uint32_t)(FAULT_MOTOR_INIT_FAILED | FAULT_INVALID_MOTOR_COMMAND |
      FAULT_INTERNAL_STATE | FAULT_EMERGENCY_STOP | FAULT_SCHEDULER_INIT_FAILED |
      FAULT_CONTROL_OVERRUN | FAULT_INVALID_CONTROL_DT | FAULT_INVALID_CONTROL_OUTPUT |
      FAULT_POSITION_LIMIT | FAULT_DEBUG_RX_OVERFLOW);
}

bool MotorDriver_BeginStandaloneCycle(void)
{
  if (MOTOR_STANDALONE_CYCLE_MODE == 0 || __get_PRIMASK() != 0U) { return false; }
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  if (standalone_window_active || response_active || feedback_window_active || web_window_active ||
      off_cycle_window_active || !MotorDriver_AreAllDisabled() ||
      MotorDriver_StandaloneBlockingFaults() != 0U || motor_duty_limit < MOTOR_STANDALONE_DUTY) {
    __set_PRIMASK(irq_state); return false;
  }
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    if (!pwm_started[i]) { __set_PRIMASK(irq_state); return false; }
  }
  standalone_heartbeat_ms = HAL_GetTick();
  standalone_coast_ms = standalone_heartbeat_ms;
  standalone_wait_ms = MOTOR_STANDALONE_BOOT_DELAY_MS;
  standalone_coast_pending = true;
  standalone_last_elapsed_ms = 0U; standalone_stop = MOTOR_FEEDBACK_NONE;
  standalone_window_active = true;
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_StandaloneHeartbeat(void)
{
  MotorDriver_ResponseSafetyTick(HAL_GetTick()); /* Expired/stopped sessions cannot renew. */
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  if (!standalone_window_active || MotorDriver_StandaloneBlockingFaults() != 0U) {
    __set_PRIMASK(irq_state); return false;
  }
  standalone_heartbeat_ms = HAL_GetTick();
  __set_PRIMASK(irq_state); return true;
}

uint32_t MotorDriver_GetStandaloneRestMs(void)
{
  uint32_t elapsed = HAL_GetTick()-standalone_coast_ms;
  return standalone_coast_pending && elapsed < standalone_wait_ms ? standalone_wait_ms-elapsed : 0U;
}

bool MotorDriver_StartStandalonePulse(MotorId id, bool positive)
{
  if (MOTOR_STANDALONE_CYCLE_MODE == 0 || !MotorDriver_IsValidId(id) || __get_PRIMASK() != 0U ||
      !standalone_window_active || standalone_pulse_active ||
      !pwm_started[id] || MOTOR_STANDALONE_DUTY > motor_config[id].max_duty ||
      MOTOR_STANDALONE_DUTY > motor_duty_limit || MotorDriver_GetStandaloneRestMs() != 0U) { return false; }
  if (MOTOR_ENABLE_SETTLE_MS > 0U) { HAL_Delay(MOTOR_ENABLE_SETTLE_MS); }
  MotorDriver_ResponseSafetyTick(HAL_GetTick());
  uint32_t irq_state = __get_PRIMASK(); __disable_irq();
  uint32_t now = HAL_GetTick();
  if (!standalone_window_active || standalone_pulse_active || response_active || feedback_window_active ||
      web_window_active || off_cycle_window_active || !MotorDriver_AreAllDisabled() ||
      MotorDriver_StandaloneBlockingFaults() != 0U || MOTOR_STANDALONE_DUTY > motor_duty_limit ||
      MotorDriver_GetStandaloneRestMs() != 0U) {
    __set_PRIMASK(irq_state); return false;
  }
  const MotorHardware *hardware = &motor_hardware[id];
  if (!MotorDriver_PwmRegisterReady(hardware->rpwm_timer, hardware->rpwm_channel) ||
      !MotorDriver_PwmRegisterReady(hardware->lpwm_timer, hardware->lpwm_channel)) {
    __set_PRIMASK(irq_state); Fault_Set(FAULT_MOTOR_INIT_FAILED); MotorDriver_DisableAll(); return false;
  }
  standalone_start_ms = now; standalone_pulse_active = true; standalone_coast_pending = false;
  float duty = (positive ? MOTOR_STANDALONE_DUTY : -MOTOR_STANDALONE_DUTY) * (float)motor_config[id].pwm_sign;
  uint32_t compare = MotorDriver_CommandToCompare(duty > 0.0f ? hardware->rpwm_timer : hardware->lpwm_timer, fabsf(duty));
  HAL_GPIO_WritePin(hardware->enable_port, hardware->enable_pin, GPIO_PIN_SET);
  motor_states[id].enabled = true;
  MotorDriver_WriteCompare(id, duty > 0.0f ? compare : 0U, duty < 0.0f ? compare : 0U);
  motor_states[id].target_command = motor_states[id].applied_command = duty;
  web_diagnostic_current = (MotorWebPulseDiagnostic){0};
  web_diagnostic_current.standalone_cycle = true;
  web_diagnostic_current.pulse_id = ++web_diagnostic_id;
  web_diagnostic_current.start_ms = now; web_diagnostic_current.time_ms = HAL_GetTick();
  web_diagnostic_current.requested_ms = MOTOR_STANDALONE_PULSE_MS;
  web_diagnostic_current.mask = (uint8_t)(1U << (unsigned)id);
  web_diagnostic_current.duty_permille = positive ? (int32_t)(MOTOR_STANDALONE_DUTY*1000.0f) : -(int32_t)(MOTOR_STANDALONE_DUTY*1000.0f);
  web_diagnostic_current.reason = MOTOR_WEB_PULSE_START;
  MotorDriver_WebDiagnosticSnapshot(&web_diagnostic_current);
  web_diagnostic_active = true; MotorDriver_WebDiagnosticPush(&web_diagnostic_current);
  __set_PRIMASK(irq_state); return true;
}

bool MotorDriver_IsStandaloneActive(void) { return standalone_window_active; }
bool MotorDriver_IsStandaloneOutputActive(void) { return standalone_window_active && standalone_pulse_active; }
uint32_t MotorDriver_GetStandaloneLastElapsedMs(void) { return standalone_last_elapsed_ms; }
MotorFeedbackStop MotorDriver_GetStandaloneStopReason(void) { return standalone_stop; }

void MotorDriver_Update(void)
{
  uint32_t drive_count = 0U;
  uint32_t index;

  if (standalone_window_active || response_active || feedback_window_active || web_window_active || off_cycle_window_active)
  {
    MotorDriver_ResponseSafetyTick(HAL_GetTick());
    return; /* Exact leased PWM, no controller may alter or extend it. */
  }
  if (IMU_PD_SHADOW_MODE != 0 || MOTOR_STANDALONE_CYCLE_MODE != 0)
  {
    MotorDriver_DisableAll();
    return;
  }

  if (Fault_HasCritical())
  {
    MotorDriver_DisableAll();
    return;
  }

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (motor_states[index].enabled &&
        (motor_states[index].target_command != 0.0f))
    {
      ++drive_count;
    }
  }
  if (drive_count > MOTOR_MAX_SIMULTANEOUS_DRIVE)
  {
    Fault_Set(FAULT_INTERNAL_STATE);
    MotorDriver_DisableAll();
    return;
  }

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    MotorState *state = &motor_states[index];
    float target = state->target_command;
    uint32_t compare;

    if (!state->enabled || (target == 0.0f))
    {
      MotorDriver_WriteCompare((MotorId)index, 0U, 0U);
      state->applied_command = 0.0f;
      if (target == 0.0f)
      {
        reversal_guard_ticks[index] = 0U;
      }
      continue;
    }

    if ((state->applied_command * target) < 0.0f)
    {
      MotorDriver_WriteCompare((MotorId)index, 0U, 0U);
      state->applied_command = 0.0f;
      reversal_guard_ticks[index] = MOTOR_REVERSAL_GUARD_TICKS;
      continue;
    }
    if (reversal_guard_ticks[index] > 0U)
    {
      MotorDriver_WriteCompare((MotorId)index, 0U, 0U);
      --reversal_guard_ticks[index];
      continue;
    }

    if (target > 0.0f)
    {
      compare = MotorDriver_CommandToCompare(
          motor_hardware[index].rpwm_timer, fabsf(target));
      MotorDriver_WriteCompare((MotorId)index, compare, 0U);
    }
    else
    {
      compare = MotorDriver_CommandToCompare(
          motor_hardware[index].lpwm_timer, fabsf(target));
      MotorDriver_WriteCompare((MotorId)index, 0U, compare);
    }
    state->applied_command = target;
  }
}

const MotorState *MotorDriver_GetState(MotorId id)
{
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return NULL;
  }
  return &motor_states[id];
}

const MotorConfig *MotorDriver_GetConfig(MotorId id)
{
  if (!MotorDriver_IsValidId(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return NULL;
  }
  return &motor_config[id];
}

bool MotorDriver_SetDutyLimit(float normalized_limit)
{
  if (!isfinite(normalized_limit) ||
      (normalized_limit < 0.0f) ||
      (normalized_limit > MOTOR_TEST_MAX_DUTY))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    MotorDriver_DisableAll();
    return false;
  }
  motor_duty_limit = normalized_limit;
  if (off_cycle_window_active && normalized_limit < MOTOR_OFF_CYCLE_DUTY) { MotorDriver_DisableAll(); }
  if (standalone_window_active && normalized_limit < MOTOR_STANDALONE_DUTY) { MotorDriver_DisableAll(); }
  if (web_window_active && normalized_limit < BODY_WEB_MAX_DUTY) { MotorDriver_DisableAll(); }
  if (response_active)
  {
    /* A runtime reduction cannot silently leave the lease above its new cap. */
    for (uint32_t index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
    {
      if (((response_mask & (1U << index)) != 0U) &&
          (fabsf(motor_states[index].target_command) > normalized_limit))
      {
        MotorDriver_DisableAll();
        break;
      }
    }
  }
  if (normalized_limit == 0.0f)
  {
    MotorDriver_DisableAll();
  }
  return true;
}

float MotorDriver_GetDutyLimit(void)
{
  return motor_duty_limit;
}

bool Motor_Init(void)
{
  return MotorDriver_Init() && MotorDriver_StartPwm();
}

bool Motor_SetDutyLimit(float normalized_limit)
{
  return MotorDriver_SetDutyLimit(normalized_limit);
}

float Motor_GetDutyLimit(void)
{
  return MotorDriver_GetDutyLimit();
}

void Motor_Enable(MotorId id, bool enable)
{
  if (enable)
  {
    (void)MotorDriver_Enable(id);
  }
  else
  {
    MotorDriver_Disable(id);
  }
}

void Motor_EnableAll(bool enable)
{
  if (enable)
  {
    (void)MotorDriver_EnableAll();
  }
  else
  {
    MotorDriver_DisableAll();
  }
}

void Motor_Stop(MotorId id) { MotorDriver_Stop(id); }
void Motor_StopAll(void) { MotorDriver_StopAll(); }
void Motor_EmergencyDisable(void) { MotorDriver_DisableAll(); }
bool Motor_SetSignedDuty(MotorId id, float command)
{
  return MotorDriver_SetDuty(id, command);
}
void Motor_Update(void) { MotorDriver_Update(); }
const MotorState *Motor_GetState(MotorId id)
{
  return MotorDriver_GetState(id);
}
