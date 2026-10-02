#include "encoder.h"

#include "app_config.h"
#include "debug_log.h"
#include "fault.h"
#include "main.h"
#include "motor.h"
#include "tim.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>

typedef struct
{
  TIM_HandleTypeDef *timer;
  GPIO_TypeDef *channel_a_port;
  uint16_t channel_a_pin;
  GPIO_TypeDef *channel_b_port;
  uint16_t channel_b_pin;
} EncoderHardware;

static const EncoderHardware encoder_hardware[MOTOR_COUNT] =
{
  { &htim2, MOTOR_FL_ENC_A_GPIO_Port, MOTOR_FL_ENC_A_Pin,
             MOTOR_FL_ENC_B_GPIO_Port, MOTOR_FL_ENC_B_Pin },
  { &htim3, MOTOR_FR_ENC_A_GPIO_Port, MOTOR_FR_ENC_A_Pin,
             MOTOR_FR_ENC_B_GPIO_Port, MOTOR_FR_ENC_B_Pin },
  { &htim4, MOTOR_RL_ENC_A_GPIO_Port, MOTOR_RL_ENC_A_Pin,
             MOTOR_RL_ENC_B_GPIO_Port, MOTOR_RL_ENC_B_Pin },
  { &htim5, MOTOR_RR_ENC_A_GPIO_Port, MOTOR_RR_ENC_A_Pin,
             MOTOR_RR_ENC_B_GPIO_Port, MOTOR_RR_ENC_B_Pin }
};

static const int8_t encoder_default_sign[MOTOR_COUNT] =
{
  MOTOR_FL_ENCODER_SIGN,
  MOTOR_FR_ENCODER_SIGN,
  MOTOR_RL_ENCODER_SIGN,
  MOTOR_RR_ENCODER_SIGN
};

static EncoderState encoder_states[MOTOR_COUNT];
static float encoder_counts_per_revolution[MOTOR_COUNT];
static uint32_t reported_speed_fault_mask;

static bool Encoder_IsValidId(MotorId id)
{
  return ((uint32_t)id < (uint32_t)MOTOR_COUNT);
}

static bool Encoder_CalculateDelta(MotorId id,
                                   uint32_t previous,
                                   uint32_t current,
                                   int32_t *delta_out)
{
  uint64_t arr;
  uint64_t modulus;
  uint64_t forward;
  int64_t signed_delta;

  if (delta_out == NULL)
  {
    return false;
  }

  arr = (uint64_t)__HAL_TIM_GET_AUTORELOAD(encoder_hardware[id].timer);
  modulus = arr + 1ULL;
  previous = (uint32_t)((uint64_t)previous % modulus);
  current = (uint32_t)((uint64_t)current % modulus);
  if (current >= previous)
  {
    forward = (uint64_t)current - (uint64_t)previous;
  }
  else
  {
    forward = modulus - (uint64_t)previous + (uint64_t)current;
  }

  if (forward > (modulus / 2ULL))
  {
    signed_delta = (int64_t)forward - (int64_t)modulus;
  }
  else
  {
    signed_delta = (int64_t)forward;
  }

  signed_delta *= (int64_t)encoder_states[id].direction_sign;
  if ((signed_delta > INT32_MAX) || (signed_delta < INT32_MIN))
  {
    return false;
  }
  *delta_out = (int32_t)signed_delta;
  return true;
}

void Encoder_Init(void)
{
  uint32_t index;

  reported_speed_fault_mask = 0U;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    encoder_states[index].raw_count =
        __HAL_TIM_GET_COUNTER(encoder_hardware[index].timer);
    encoder_states[index].delta_count = 0;
    encoder_states[index].relative_count = 0;
    encoder_states[index].count_per_second = 0.0f;
    encoder_states[index].position_revolutions = 0.0f;
    encoder_states[index].rpm = 0.0f;
    encoder_states[index].direction_sign = encoder_default_sign[index];
    encoder_states[index].position_valid = false;
    encoder_states[index].rpm_valid = false;
    encoder_counts_per_revolution[index] = 0.0f;
    if ((MOTOR_ENCODER_PPR_CONFIRMED != 0) && (MOTOR_OUTPUT_COUNTS_PER_REV > 0.0f))
    {
      encoder_counts_per_revolution[index] = MOTOR_OUTPUT_COUNTS_PER_REV;
      encoder_states[index].position_valid = true;
      encoder_states[index].rpm_valid = true;
    }
  }
}

bool Encoder_StartAll(void)
{
  bool success = true;
  uint32_t index;

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (HAL_TIM_Encoder_Start(encoder_hardware[index].timer,
                              TIM_CHANNEL_ALL) != HAL_OK)
    {
      success = false;
      Fault_Set(FAULT_ENCODER_INIT_FAILED);
    }
    encoder_states[index].raw_count =
        __HAL_TIM_GET_COUNTER(encoder_hardware[index].timer);
  }
  return success;
}

void Encoder_Zero(MotorId id)
{
  if (!Encoder_IsValidId(id))
  {
    Fault_Set(FAULT_ENCODER_INVALID);
    return;
  }

  MotorDriver_Disable(id);
  encoder_states[id].raw_count =
      __HAL_TIM_GET_COUNTER(encoder_hardware[id].timer);
  encoder_states[id].delta_count = 0;
  encoder_states[id].relative_count = 0;
  encoder_states[id].count_per_second = 0.0f;
  encoder_states[id].position_revolutions = 0.0f;
  encoder_states[id].rpm = 0.0f;
}

void Encoder_ZeroAll(void)
{
  uint32_t index;

  MotorDriver_DisableAll();
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    Encoder_Zero((MotorId)index);
  }
}

void Encoder_SynchronizeRawCounts(void)
{
  uint32_t index;
  if (!MotorDriver_AreAllDisabled()) { Fault_Set(FAULT_ENCODER_INVALID); return; }
  for (index = 0U; index < MOTOR_COUNT; ++index)
  {
    encoder_states[index].raw_count = encoder_hardware[index].timer->Instance->CNT;
    encoder_states[index].delta_count = 0;
    encoder_states[index].count_per_second = 0.0f;
  }
}

void Encoder_UpdateAll(float dt_s)
{
  uint32_t index;

  if (!isfinite(dt_s) || (dt_s <= 0.0f) || (dt_s > 0.1f))
  {
    Fault_Set(FAULT_INVALID_CONTROL_DT);
    return;
  }

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    EncoderState *state = &encoder_states[index];
    uint32_t current = __HAL_TIM_GET_COUNTER(encoder_hardware[index].timer);
    int32_t delta;

    if (!Encoder_CalculateDelta((MotorId)index,
                                state->raw_count,
                                current,
                                &delta))
    {
      Fault_Set(FAULT_ENCODER_INVALID);
      delta = 0;
    }
    if ((ENCODER_MAX_PLAUSIBLE_CPS > 0.0f) &&
        (fabsf((float)delta / dt_s) > ENCODER_MAX_PLAUSIBLE_CPS))
    {
      if ((reported_speed_fault_mask & (1UL << index)) == 0U)
      {
        reported_speed_fault_mask |= (1UL << index);
        DebugLog_Printf(
            "[ENCODER] m%lu implausible delta=%ld dt_ms=%lu cps=%ld; PWM disabled\r\n",
            (unsigned long)index,
            (long)delta,
            (unsigned long)(dt_s * 1000.0f + 0.5f),
            (long)((float)delta / dt_s));
      }
      Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED);
    }
    if ((ENCODER_MAX_DELTA_PER_CONTROL_TICK > 0U) &&
        (((delta >= 0) ? (uint32_t)delta : (uint32_t)(-(int64_t)delta)) >
         ENCODER_MAX_DELTA_PER_CONTROL_TICK))
    {
      Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED);
      delta = 0;
    }

    state->raw_count = current;
    state->delta_count = delta;
    state->relative_count += (int64_t)delta;
    state->count_per_second = (float)delta / dt_s;
    if (encoder_counts_per_revolution[index] > 0.0f)
    {
      state->position_revolutions =
          (float)state->relative_count / encoder_counts_per_revolution[index];
      state->rpm = (state->count_per_second * 60.0f) /
                   encoder_counts_per_revolution[index];
      state->position_valid = true;
      state->rpm_valid = true;
    }
    else
    {
      state->position_revolutions = 0.0f;
      state->rpm = 0.0f;
      state->position_valid = false;
      state->rpm_valid = false;
    }
  }
}

uint32_t Encoder_GetRawCount(MotorId id)
{
  const EncoderState *state = Encoder_GetState(id);
  return (state != NULL) ? state->raw_count : 0U;
}

int64_t Encoder_GetRelativeCount(MotorId id)
{
  const EncoderState *state = Encoder_GetState(id);
  return (state != NULL) ? state->relative_count : 0LL;
}

int32_t Encoder_GetDelta(MotorId id)
{
  const EncoderState *state = Encoder_GetState(id);
  return (state != NULL) ? state->delta_count : 0;
}

float Encoder_GetSpeedCountsPerSecond(MotorId id)
{
  const EncoderState *state = Encoder_GetState(id);
  return (state != NULL) ? state->count_per_second : 0.0f;
}

float Encoder_GetPosition(MotorId id)
{
  const EncoderState *state = Encoder_GetState(id);
  return ((state != NULL) && state->position_valid) ?
      state->position_revolutions : 0.0f;
}

bool Encoder_GetInputLevels(MotorId id, bool *channel_a_high,
                            bool *channel_b_high)
{
  const EncoderHardware *hardware;

  if (!Encoder_IsValidId(id) || (channel_a_high == NULL) ||
      (channel_b_high == NULL))
  {
    Fault_Set(FAULT_ENCODER_INVALID);
    return false;
  }

  hardware = &encoder_hardware[id];
  *channel_a_high =
      HAL_GPIO_ReadPin(hardware->channel_a_port, hardware->channel_a_pin) ==
      GPIO_PIN_SET;
  *channel_b_high =
      HAL_GPIO_ReadPin(hardware->channel_b_port, hardware->channel_b_pin) ==
      GPIO_PIN_SET;
  return true;
}

bool Encoder_SetDirectionSign(MotorId id, int8_t direction_sign)
{
  if (!Encoder_IsValidId(id) ||
      ((direction_sign != 1) && (direction_sign != -1)))
  {
    Fault_Set(FAULT_ENCODER_INVALID);
    return false;
  }
  encoder_states[id].direction_sign = direction_sign;
  return true;
}

bool Encoder_SetCountsPerRevolution(MotorId id, float counts_per_revolution)
{
  if (!Encoder_IsValidId(id))
  {
    Fault_Set(FAULT_ENCODER_INVALID);
    return false;
  }
  if (!isfinite(counts_per_revolution) || (counts_per_revolution <= 0.0f))
  {
    encoder_counts_per_revolution[id] = 0.0f;
    encoder_states[id].position_valid = false;
    encoder_states[id].rpm_valid = false;
    return false;
  }

  encoder_counts_per_revolution[id] = counts_per_revolution;
  encoder_states[id].position_valid = true;
  encoder_states[id].rpm_valid = true;
  return true;
}

const EncoderState *Encoder_GetState(MotorId id)
{
  if (!Encoder_IsValidId(id))
  {
    Fault_Set(FAULT_ENCODER_INVALID);
    return NULL;
  }
  return &encoder_states[id];
}

static uint32_t Encoder_PinIndex(uint16_t pin)
{
  uint32_t index = 0U;
  while ((index < 15U) && ((pin & (1U << index)) == 0U)) { ++index; }
  return index;
}

static uint8_t Encoder_ReadAB(const EncoderHardware *hardware)
{
  uint32_t a = hardware->channel_a_port->IDR;
  uint32_t b = (hardware->channel_a_port == hardware->channel_b_port) ?
      a : hardware->channel_b_port->IDR;
  return (uint8_t)(((a & hardware->channel_a_pin) != 0U ? 2U : 0U) |
                   ((b & hardware->channel_b_pin) != 0U ? 1U : 0U));
}

bool Encoder_ReadHardwareSnapshot(MotorId id, EncoderHardwareSnapshot *snapshot)
{
  const EncoderHardware *hardware;
  uint32_t a;
  uint32_t b;
  if (!Encoder_IsValidId(id) || (snapshot == NULL)) { return false; }
  hardware = &encoder_hardware[id];
  a = Encoder_PinIndex(hardware->channel_a_pin);
  b = Encoder_PinIndex(hardware->channel_b_pin);
  snapshot->timer_number = (uint32_t)id + 2U;
  snapshot->cnt = hardware->timer->Instance->CNT;
  snapshot->arr = hardware->timer->Instance->ARR;
  snapshot->psc = hardware->timer->Instance->PSC;
  snapshot->cr1 = hardware->timer->Instance->CR1;
  snapshot->smcr = hardware->timer->Instance->SMCR;
  snapshot->ccmr1 = hardware->timer->Instance->CCMR1;
  snapshot->ccer = hardware->timer->Instance->CCER;
  snapshot->a_mode = (uint8_t)((hardware->channel_a_port->MODER >> (a * 2U)) & 3U);
  snapshot->b_mode = (uint8_t)((hardware->channel_b_port->MODER >> (b * 2U)) & 3U);
  snapshot->a_pull = (uint8_t)((hardware->channel_a_port->PUPDR >> (a * 2U)) & 3U);
  snapshot->b_pull = (uint8_t)((hardware->channel_b_port->PUPDR >> (b * 2U)) & 3U);
  snapshot->a_af = (uint8_t)((hardware->channel_a_port->AFR[a / 8U] >>
                             ((a % 8U) * 4U)) & 15U);
  snapshot->b_af = (uint8_t)((hardware->channel_b_port->AFR[b / 8U] >>
                             ((b % 8U) * 4U)) & 15U);
  snapshot->ab = Encoder_ReadAB(hardware);
  return true;
}

bool Encoder_ProbeInputs(MotorId id, EncoderInputProbe *probe)
{
  /* Positive sampled order: 00 -> 01 -> 11 -> 10 -> 00; no physical sign claim. */
  static const int8_t transition[16] =
      { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };
  const EncoderHardware *hardware;
  uint32_t start_tick;
  uint32_t start_cycle;
  uint32_t previous_cycle;
  uint32_t cycle_budget;
  uint32_t index;
  uint8_t previous_ab;
  if (!Encoder_IsValidId(id) || (probe == NULL) ||
      !MotorDriver_AreAllDisabled()) { return false; }
  hardware = &encoder_hardware[id];
  *probe = (EncoderInputProbe){ 0 };
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  start_cycle = DWT->CYCCNT;
  for (index = 0U; index < 8U; ++index) { __NOP(); }
  probe->cycle_counter_available = DWT->CYCCNT != start_cycle;
  probe->system_core_clock = SystemCoreClock;
  cycle_budget = SystemCoreClock / 100U;
  start_tick = HAL_GetTick();
  start_cycle = DWT->CYCCNT;
  previous_cycle = start_cycle;
  previous_ab = Encoder_ReadAB(hardware);
  probe->raw_start = hardware->timer->Instance->CNT;
  while ((probe->samples < 20000U) &&
         ((HAL_GetTick() - start_tick) < 10U))
  {
    uint8_t ab = Encoder_ReadAB(hardware);
    uint8_t changed = ab ^ previous_ab;
    uint32_t cycle = DWT->CYCCNT;
    uint32_t gap = cycle - previous_cycle;
    if (changed & 2U) { ++probe->a_edges; }
    if (changed & 1U) { ++probe->b_edges; }
    if (changed == 3U) { ++probe->invalid_transitions; }
    probe->sampled_net += transition[(previous_ab << 2U) | ab];
    previous_ab = ab;
    previous_cycle = cycle;
    if (gap > probe->max_gap_cycles) { probe->max_gap_cycles = gap; }
    ++probe->samples;
    if (probe->cycle_counter_available && ((cycle - start_cycle) >= cycle_budget))
    {
      break;
    }
  }
  probe->elapsed_cycles = DWT->CYCCNT - start_cycle;
  probe->raw_end = hardware->timer->Instance->CNT;
  return Encoder_CalculateDelta(id, probe->raw_start, probe->raw_end,
                                 &probe->timer_delta);
}

void Encoder_Reset(MotorId id) { Encoder_Zero(id); }
int64_t Encoder_GetPositionCount(MotorId id)
{
  return Encoder_GetRelativeCount(id);
}
float Encoder_GetSpeedCps(MotorId id)
{
  return Encoder_GetSpeedCountsPerSecond(id);
}
