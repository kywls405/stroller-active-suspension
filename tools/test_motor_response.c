/* Host-only driver tests. Fake GPIO/timers/clock; never opens hardware.
 * Compile this one translation unit with -I2026_Capstone/Inc.
 * Also compile with MOTOR_RESPONSE_TEST_MODE=0 to verify the kill switch.
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

/* Skip the target HAL headers when including the real driver below. */
#define __MAIN_H
#define __TIM_H__
typedef struct { uint32_t pins, ODR; } GPIO_TypeDef;
typedef struct { uint32_t CR1, CCER, BDTR; } FakeTimerRegisters;
typedef struct { uint32_t arr, compare[4]; FakeTimerRegisters *Instance; } TIM_HandleTypeDef;
static FakeTimerRegisters fake_tim1, fake_tim8, fake_tim10, fake_tim11;
#define TIM1 (&fake_tim1)
#define TIM8 (&fake_tim8)
#define TIM_CR1_CEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_BDTR_MOE 32768U
static GPIO_TypeDef fake_gpio;
static TIM_HandleTypeDef htim1, htim8, htim10, htim11;
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_CHANNEL_3 8U
#define TIM_CHANNEL_4 12U
#define MOTOR_FL_EN_GPIO_Port (&fake_gpio)
#define MOTOR_FR_EN_GPIO_Port (&fake_gpio)
#define MOTOR_RL_EN_GPIO_Port (&fake_gpio)
#define MOTOR_RR_EN_GPIO_Port (&fake_gpio)
#define MOTOR_FL_EN_Pin 1U
#define MOTOR_FR_EN_Pin 2U
#define MOTOR_RL_EN_Pin 4U
#define MOTOR_RR_EN_Pin 8U
#define GPIO_PIN_RESET 0U
#define GPIO_PIN_SET 1U
#define HAL_OK 0
#define __HAL_TIM_GET_AUTORELOAD(timer) ((timer)->arr)
#define __HAL_TIM_SET_COMPARE(timer, channel, value) ((timer)->compare[(channel)/4U] = (value))
#define __HAL_TIM_GET_COMPARE(timer, channel) ((timer)->compare[(channel)/4U])

#include "motor.h"
#include "fault.h"
#include "app_config.h"
static uint32_t fake_tick, fake_primask, delay_extra_ms;
static bool stop_in_delay, fail_pwm;
static FaultFlag fault_in_delay;
static uint32_t HAL_GetTick(void) { return fake_tick; }
static uint32_t __get_PRIMASK(void) { return fake_primask; }
static void __disable_irq(void) { fake_primask = 1U; }
static void __set_PRIMASK(uint32_t value) { fake_primask = value; }
static int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  if (!fail_pwm) {
    timer->Instance->CR1 |= TIM_CR1_CEN;
    timer->Instance->CCER |= TIM_CCER_CC1E << channel;
    timer->Instance->BDTR |= TIM_BDTR_MOE;
  }
  return fail_pwm ? 1 : HAL_OK;
}
static void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, uint32_t value)
{
  if (value) { port->pins |= pin; }
  else { port->pins &= ~(uint32_t)pin; }
  port->ODR = port->pins;
}
static uint32_t HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{ return (port->pins & pin) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET; }
static void HAL_Delay(uint32_t ms)
{
  assert(fake_primask == 0U);
  fake_tick += ms + delay_extra_ms;
  if (fault_in_delay != FAULT_NONE) { Fault_Set(fault_in_delay); }
  if (stop_in_delay) { MotorDriver_DisableAll(); }
  MotorDriver_ResponseSafetyTick(fake_tick);
}

#include "../2026_Capstone/Src/fault.c"
#include "../2026_Capstone/Src/motor.c"

static void assert_off_at(unsigned line)
{
  if (fake_gpio.pins != 0U) {
    fprintf(stderr, "expected OFF at test line %u: tick=%u EN=%u off_owner=%u paused=%u\n",
        line, fake_tick, fake_gpio.pins, MotorDriver_IsOffCycleActive(), MotorDriver_IsOffCyclePaused());
  }
  assert(fake_gpio.pins == 0U);
  assert(MotorDriver_AreAllDisabled());
  assert(!MotorDriver_IsResponsePulseActive());
  assert(!MotorDriver_IsWebOutputActive());
  assert(!MotorDriver_IsOffCycleOutputActive());
  assert(!MotorDriver_IsStandaloneOutputActive());
  for (unsigned id = 0U; id < MOTOR_COUNT; ++id)
  {
    const MotorState *s = MotorDriver_GetState((MotorId)id);
    assert(s->rpwm_compare == 0U && s->lpwm_compare == 0U);
    assert(s->target_command == 0.0f && s->applied_command == 0.0f);
  }
}
#define assert_off() assert_off_at(__LINE__)

static void reset_driver(void)
{
  fake_tick = 100U; fake_primask = 0U; delay_extra_ms = 0U;
  stop_in_delay = false; fail_pwm = false; fault_in_delay = FAULT_NONE;
  htim1.arr = htim8.arr = htim10.arr = htim11.arr = 999U;
  fake_tim1 = fake_tim8 = fake_tim10 = fake_tim11 = (FakeTimerRegisters){0};
  htim1.Instance = &fake_tim1; htim8.Instance = &fake_tim8;
  htim10.Instance = &fake_tim10; htim11.Instance = &fake_tim11;
  Fault_Init();
  assert(MotorDriver_Init());
  assert(MotorDriver_StartPwm());
  assert_off();
}

static void test_locked_and_rejected(void)
{
  reset_driver();
  assert(!MotorDriver_Enable(MOTOR_FL));
  assert(!MotorDriver_EnableAll());
  assert(!MotorDriver_SetDuty(MOTOR_FL, 0.10f));
  assert(!MotorDriver_StartResponsePulse(MOTOR_COUNT, 0.10f, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, NAN, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, INFINITY, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.0f, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.401f, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, -0.401f, 50U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 19U));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 251U));
  assert(!MotorDriver_StartResponsePulseMask(0U, 0.10f, 50U));
  assert(!MotorDriver_StartResponsePulseMask(3U, 0.10f, 50U));
  assert(!MotorDriver_StartResponsePulseMask(15U, 0.10f, 50U));
  fake_primask = 1U;
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
  assert(fake_primask == 1U);
  fake_primask = 0U;
  assert_off();
}

static void test_allowed_pairs(void)
{
  const uint8_t masks[] = { 0x09U, 0x06U };
  for (unsigned pair = 0U; pair < 2U; ++pair)
  {
    for (int sign = -1; sign <= 1; sign += 2)
    {
      reset_driver();
      assert(MotorDriver_StartResponsePulseMask(
          masks[pair], sign * MOTOR_RESPONSE_MAX_DUTY, 100U));
      assert(fake_gpio.pins == masks[pair]);
      for (unsigned id = 0U; id < MOTOR_COUNT; ++id)
      {
        const MotorState *s = MotorDriver_GetState((MotorId)id);
        bool selected = (masks[pair] & (1U << id)) != 0U;
        assert(s->enabled == selected);
        assert((s->lpwm_compare > 0U) == (selected && sign < 0));
        assert((s->rpwm_compare > 0U) == (selected && sign > 0));
      }
      assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
      fake_tick = 200U;
      MotorDriver_ResponseSafetyTick(fake_tick);
      assert_off();
    }
    for (unsigned scenario = 0U; scenario < 3U; ++scenario)
    {
      reset_driver();
      assert(MotorDriver_StartResponsePulseMask(masks[pair], 0.40f, 100U));
      if (scenario == 0U) { MotorDriver_Stop(pair == 0U ? MOTOR_RR : MOTOR_FR); }
      if (scenario == 1U) { assert(MotorDriver_SetDutyLimit(0.30f)); }
      if (scenario == 2U) {
        Fault_Set(FAULT_EMERGENCY_STOP);
        MotorDriver_ResponseSafetyTick(fake_tick);
      }
      assert_off();
      MotorDriver_Update();
      assert_off();
    }
  }
}

static void test_runtime_cap_matches_response_configuration(void)
{
  reset_driver();
  assert(MotorDriver_SetDutyLimit(COMMISSIONING_MAX_DUTY));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.40f, 100U));
  assert_off();
  assert(MotorDriver_SetDutyLimit(MOTOR_MAX_DUTY_DEFAULT));
  assert(MotorDriver_GetDutyLimit() == MOTOR_MAX_DUTY_DEFAULT);
  assert(MotorDriver_StartResponsePulse(MOTOR_FL, 0.40f, 100U));
  MotorDriver_DisableAll();
  assert_off();
}

static void test_deadline_signs_and_exclusivity(void)
{
  for (unsigned id = 0U; id < MOTOR_COUNT; ++id)
  {
    for (int sign = -1; sign <= 1; sign += 2)
    {
      reset_driver();
      assert(MotorDriver_StartResponsePulse(
          (MotorId)id, sign * MOTOR_RESPONSE_MAX_DUTY, 250U));
      assert(fake_primask == 0U);
      assert(fake_gpio.pins == (1U << id));
      const MotorState *s = MotorDriver_GetState((MotorId)id);
      assert((s->rpwm_compare > 0U) == (sign > 0));
      assert((s->lpwm_compare > 0U) == (sign < 0));
      assert(!MotorDriver_StartResponsePulse((MotorId)((id + 1U) % 4U), 0.10f, 50U));
      fake_tick = 349U;
      MotorDriver_Update();
      assert(MotorDriver_IsResponsePulseActive());
      fake_tick = 350U;
      MotorDriver_ResponseSafetyTick(fake_tick);
      assert_off();
      MotorDriver_Update();
      assert_off(); /* No automatic re-enable after the deadline. */
    }
  }
}

static void test_fault_scope(void)
{
  reset_driver();
  Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED);
  assert(Fault_HasCritical()); /* Original global policy was not weakened. */
  assert(MotorDriver_ResponseBlockingFaults() == 0U);
  assert(!MotorDriver_Enable(MOTOR_FL));
  assert(MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
  assert(Fault_GetFlags() & FAULT_ENCODER_DELTA_EXCEEDED);
  MotorDriver_DisableAll();
  assert_off();
  uint32_t blocking = (FAULT_CRITICAL_MASK & ~(uint32_t)FAULT_ENCODER_DELTA_EXCEEDED) |
      FAULT_UART2_ERROR | FAULT_DEBUG_UART_ERROR | FAULT_DEBUG_RX_OVERFLOW;
  for (unsigned bit = 0U; bit < 32U; ++bit)
  {
    if ((blocking & (1U << bit)) == 0U) { continue; }
    reset_driver();
    Fault_Set((FaultFlag)(1U << bit));
    assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
    assert_off();
    reset_driver();
    assert(MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
    Fault_Set((FaultFlag)(1U << bit));
    MotorDriver_ResponseSafetyTick(fake_tick);
    assert_off();
  }
}

static void test_preparation_races_and_stop(void)
{
  for (unsigned scenario = 0U; scenario < 3U; ++scenario)
  {
    reset_driver();
    if (scenario == 0U) { delay_extra_ms = 50U; }
    if (scenario == 1U) { stop_in_delay = true; }
    if (scenario == 2U) { fault_in_delay = FAULT_EMERGENCY_STOP; }
    assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
    assert_off();
  }
  for (unsigned stop = 0U; stop < 7U; ++stop)
  {
    reset_driver();
    assert(MotorDriver_StartResponsePulse(MOTOR_RR, -0.10f, 50U));
    if (stop == 0U) { MotorDriver_Stop(MOTOR_RR); }
    if (stop == 1U) { MotorDriver_StopAll(); }
    if (stop == 2U) { MotorDriver_Disable(MOTOR_RR); }
    if (stop == 3U) { MotorDriver_DisableAll(); }
    if (stop == 4U) { assert(!MotorDriver_SetDuty(MOTOR_RR, 0.20f)); }
    if (stop == 5U) { assert(!MotorDriver_Enable(MOTOR_FL)); }
    if (stop == 6U) { assert(MotorDriver_SetDutyLimit(0.05f)); }
    assert_off();
    MotorDriver_Update();
    assert_off();
  }
  reset_driver();
  fake_tick = UINT32_MAX - 24U;
  assert(MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
  fake_tick = 24U;
  MotorDriver_ResponseSafetyTick(fake_tick);
  assert(MotorDriver_IsResponsePulseActive());
  fake_tick = 25U;
  MotorDriver_ResponseSafetyTick(fake_tick);
  assert_off();
  reset_driver();
  fail_pwm = true;
  assert(!MotorDriver_StartPwmForMotor(MOTOR_FL));
  assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
  assert_off();
}

static void test_feedback_window_budget_and_revocation(void)
{
  reset_driver();
  assert(!MotorDriver_BeginFeedbackWindow(99U, fake_tick));
  assert(!MotorDriver_BeginFeedbackWindow(1001U, fake_tick));
  assert(!MotorDriver_BeginFeedbackWindow(1000U, fake_tick - 31U));
  if (BODY_PD_TEST_MODE == 0)
  {
    assert(!MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
    return;
  }
  assert(MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
  assert(!MotorDriver_StartFeedbackPulseMask(1U, 0.4f, 100U));
  assert(!MotorDriver_StartFeedbackPulseMask(9U, 0.4f, 101U));
  assert(!MotorDriver_StartResponsePulseMask(9U, 0.4f, 100U));
  assert(MotorDriver_StartFeedbackPulseMask(6U, 0.4f, 100U));
  for (uint32_t tick = 110U; tick <= 490U; tick += 10U)
  {
    fake_tick = tick;
    MotorDriver_ResponseSafetyTick(tick);
    assert(MotorDriver_FeedbackHeartbeat(tick));
    MotorDriver_Update(); /* The shadow lock must not revoke OFF intervals. */
    assert(MotorDriver_IsFeedbackWindowActive());
  }
  assert_off();
  assert(!MotorDriver_StartFeedbackPulseMask(9U, -0.4f, 100U)); /* 290ms coast. */
  fake_tick = 500U;
  assert(MotorDriver_FeedbackHeartbeat(fake_tick));
  assert(MotorDriver_StartFeedbackPulseMask(9U, -0.4f, 100U));
  for (uint32_t tick = 510U; tick <= 1090U; tick += 10U)
  {
    fake_tick = tick;
    MotorDriver_ResponseSafetyTick(tick);
    assert(MotorDriver_FeedbackHeartbeat(tick));
  }
  assert(MotorDriver_GetFeedbackPulseCount() == 2U);
  assert(MotorDriver_GetFeedbackOnBudgetMs() == 200U);
  assert(!MotorDriver_StartFeedbackPulseMask(6U, 0.4f, 20U));
  fake_tick = 1100U;
  MotorDriver_ResponseSafetyTick(fake_tick);
  assert(!MotorDriver_IsFeedbackWindowActive());
  assert(MotorDriver_GetFeedbackStopReason() == MOTOR_FEEDBACK_DEADLINE);
  assert(!MotorDriver_FeedbackHeartbeat(fake_tick));
  assert(!MotorDriver_StartFeedbackPulseMask(6U, 0.4f, 20U));
  assert_off();

  for (unsigned failure = 0U; failure < 4U; ++failure)
  {
    reset_driver();
    assert(MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
    assert(MotorDriver_StartFeedbackPulseMask(9U, 0.4f, 100U));
    if (failure == 0U) { fake_tick = 131U; MotorDriver_ResponseSafetyTick(fake_tick); }
    if (failure == 1U) { Fault_Set(FAULT_EMERGENCY_STOP); MotorDriver_ResponseSafetyTick(fake_tick); }
    if (failure == 2U) { MotorDriver_Stop(MOTOR_FR); } /* Even an unselected stop cancels the session. */
    if (failure == 3U) { assert(MotorDriver_SetDutyLimit(0.30f)); }
    assert(!MotorDriver_IsFeedbackWindowActive());
    assert(!MotorDriver_FeedbackHeartbeat(fake_tick));
    assert(!MotorDriver_StartFeedbackPulseMask(9U, 0.4f, 20U));
    assert_off();
  }
  reset_driver();
  assert(MotorDriver_BeginFeedbackWindow(100U, fake_tick));
  delay_extra_ms = 100U; /* Whole-trial expiry during enable preparation. */
  assert(!MotorDriver_StartFeedbackPulseMask(9U, 0.4f, 100U));
  assert_off();
  assert(!MotorDriver_IsFeedbackWindowActive());
}

static void web_until(uint32_t target, bool remote)
{
  while ((int32_t)(target-fake_tick) > 0) {
    uint32_t step = target-fake_tick;
    if (step > 10U) { step = 10U; }
    fake_tick += step;
    MotorDriver_ResponseSafetyTick(fake_tick);
    assert(MotorDriver_WebHeartbeat(fake_tick, remote ? fake_tick : 0U, remote));
  }
}

static void test_web_owner_guarded_pulses(void)
{
  reset_driver();
  const uint32_t dose = BODY_WEB_MAX_PULSE_MS;
  if (BODY_WEB_PD_MODE == 0) {
    assert(!MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
    assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, dose));
    assert_off(); return;
  }
  assert(!MotorDriver_BeginWebControl(fake_tick-31U, fake_tick, true));
  assert(!MotorDriver_BeginWebControl(fake_tick, fake_tick-501U, true));
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(!MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
  assert(!MotorDriver_StartResponsePulseMask(6U, 0.4f, 100U));
  assert(!MotorDriver_ApplyWebOutput(1U, 0.4f, dose));
  assert(!MotorDriver_ApplyWebOutput(15U, 0.4f, dose));
  assert(!MotorDriver_ApplyWebOutput(6U, 0.5f, dose));
  assert(!MotorDriver_ApplyWebOutput(6U, NAN, dose));
  assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, dose+1U));
  assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, 19U));
  assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS-1U));
  assert(!MotorDriver_ApplyWebOutput(0U, 0.0f, dose));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, dose));
  uint32_t start = fake_tick;
  assert(MotorDriver_GetWebPulseCount() == 1U);
  assert(MotorDriver_GetWebWindowOnMs() == dose);
  for (unsigned n = 1U; n < dose/10U; ++n) {
    web_until(start+n*10U, true);
    assert(MotorDriver_ApplyWebOutput(6U, 0.4f, dose));
    assert(MotorDriver_IsWebOutputActive());
    assert(MotorDriver_GetWebPulseCount() == 1U); /* No renewed deadline. */
  }
  web_until(start+dose, true);
  assert_off(); assert(MotorDriver_IsWebControlActive());
  assert(MotorDriver_GetWebRestRemainingMs() == BODY_WEB_COAST_MS);
  assert(MotorDriver_ApplyWebOutput(9U, -0.4f, dose));
  assert_off();
  web_until(start+dose+BODY_WEB_COAST_MS-1U, true);
  assert(MotorDriver_ApplyWebOutput(9U, -0.4f, dose)); assert_off();
  web_until(start+dose+BODY_WEB_COAST_MS, true);
  assert(MotorDriver_ApplyWebOutput(9U, -0.4f, dose));
  assert(MotorDriver_IsEnabled(MOTOR_FL) && MotorDriver_IsEnabled(MOTOR_RR));
  assert(!MotorDriver_IsEnabled(MOTOR_FR) && !MotorDriver_IsEnabled(MOTOR_RL));
  assert(MotorDriver_GetState(MOTOR_FL)->applied_command == -0.4f);
  /* Reverse early: coast immediately, no refund, no restart before full rest. */
  web_until(fake_tick+10U, true);
  assert(MotorDriver_ApplyWebOutput(9U, 0.4f, dose)); assert_off();
  assert(MotorDriver_GetWebWindowStarts() == 2U);
  assert(MotorDriver_GetWebWindowOnMs() == 2U*dose);
  uint32_t coast = fake_tick;
  MotorDriver_DisableAll();
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, dose)); assert_off(); /* OFF/ON cannot bypass rest. */
  web_until(coast+BODY_WEB_COAST_MS, true);
  assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS));
  assert(MotorDriver_GetWebWindowOnMs() == 2U*dose && MotorDriver_GetWebWindowStarts() == 2U);
  assert(MotorDriver_GetWebStopReason() == MOTOR_FEEDBACK_DRIVE_BUDGET);
  assert(!MotorDriver_IsWebControlActive());
  assert(!MotorDriver_WebHeartbeat(fake_tick, fake_tick, true));
  assert(!(Fault_GetTelemetryFlags() & FAULT_INVALID_CONTROL_OUTPUT));
  /* A new owner cannot erase rolling dose. */
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS));
  fake_tick = start+BODY_WEB_BUDGET_WINDOW_MS+dose;
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(MotorDriver_GetWebWindowStarts() == 1U);
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS)); /* Oldest reservation expired. */
  MotorDriver_DisableAll(); assert_off();

  for (unsigned reason = 0U; reason < 4U; ++reason) {
    reset_driver();
    assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
    assert(MotorDriver_ApplyWebOutput(6U, 0.4f, dose));
    if (reason == 0U) { fake_tick += 31U; MotorDriver_ResponseSafetyTick(fake_tick); }
    if (reason == 1U) { Fault_Set(FAULT_POSITION_LIMIT); MotorDriver_ResponseSafetyTick(fake_tick); }
    if (reason == 2U) { MotorDriver_Stop(MOTOR_FL); }
    if (reason == 3U) { assert(MotorDriver_SetDutyLimit(0.3f)); }
    assert_off(); assert(!MotorDriver_IsWebControlActive());
    assert(!MotorDriver_WebHeartbeat(fake_tick, fake_tick, true));
  }
  for (unsigned scenario = 0U; scenario < 3U; ++scenario) {
    reset_driver();
    assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
    if (scenario == 0U) { stop_in_delay = true; }
    if (scenario == 1U) { delay_extra_ms = 50U; }
    if (scenario == 2U) { fault_in_delay = FAULT_EMERGENCY_STOP; }
    assert(!MotorDriver_ApplyWebOutput(6U, 0.4f, dose)); assert_off();
    assert(MotorDriver_GetWebWindowStarts() == 0U);
  }
  reset_driver();
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  for (uint32_t tick = 110U; tick <= 600U; tick += 10U) {
    fake_tick = tick; assert(MotorDriver_WebHeartbeat(tick, 100U, true));
  }
  fake_tick = 601U; MotorDriver_ResponseSafetyTick(fake_tick);
  assert(!MotorDriver_IsWebControlActive()); assert_off();
  reset_driver();
  assert(MotorDriver_BeginWebControl(fake_tick, 0U, false));
  web_until(fake_tick+1000U, false); /* Idle session need not be a one-second trial. */
  assert(MotorDriver_WebHeartbeat(fake_tick, fake_tick, true));
  assert(!MotorDriver_WebHeartbeat(fake_tick, fake_tick, false));
  MotorDriver_DisableAll(); assert_off();
  reset_driver();
  fake_tick = UINT32_MAX-40U;
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, dose));
  start = fake_tick;
  web_until(start+dose, true); assert_off();
  assert(MotorDriver_GetWebWindowOnMs() == dose);
  web_until(start+dose+BODY_WEB_COAST_MS, true);
  assert(MotorDriver_ApplyWebOutput(9U, -0.4f, dose));
  MotorDriver_DisableAll(); assert_off();
  Fault_Set(FAULT_BODY_PD_BUDGET);
  assert(!(Fault_GetTelemetryFlags() & FAULT_INVALID_CONTROL_OUTPUT));
}
static void test_web_pulse_diagnostics(void)
{
  MotorWebPulseDiagnostic record;
  reset_driver();
  assert(!MotorDriver_PopWebPulseDiagnostic(NULL));
  assert(!MotorDriver_PopWebPulseDiagnostic(&record));
  if (BODY_WEB_PD_MODE == 0) { return; }
  const MotorWebPulseReason reasons[] = {
    MOTOR_WEB_PULSE_DEADLINE, MOTOR_WEB_PULSE_ZERO_DEMAND,
    MOTOR_WEB_PULSE_OUTPUT_CHANGE, MOTOR_WEB_PULSE_EXTERNAL_STOP,
    MOTOR_WEB_PULSE_STALE, MOTOR_WEB_PULSE_FAULT
  };
  for (unsigned scenario = 0U; scenario < sizeof(reasons)/sizeof(reasons[0]); ++scenario) {
    reset_driver();
    assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
    assert(MotorDriver_ApplyWebOutput(9U, -0.4f, BODY_WEB_MIN_PULSE_MS));
    uint32_t start = fake_tick;
    assert(MotorDriver_PopWebPulseDiagnostic(&record));
    assert(record.reason == MOTOR_WEB_PULSE_START && record.pulse_id == 1U);
    assert(record.start_ms == start && record.requested_ms == BODY_WEB_MIN_PULSE_MS);
    assert(record.duty_permille == -400 && record.mask == 9U);
    assert(record.en_latch_mask == 9U && record.en_input_mask == 9U);
    assert(record.rpwm_ready_mask == 15U && record.lpwm_ready_mask == 15U);
    for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
      assert(record.rpwm_compare[i] == 0U);
      assert(record.lpwm_compare[i] == ((9U & (1U << i)) ? 400U : 0U));
      assert(record.rpwm_arr[i] == 999U && record.lpwm_arr[i] == 999U);
    }
    fake_tick = start+5U;
    assert(MotorDriver_ApplyWebOutput(9U, -0.4f, BODY_WEB_MAX_PULSE_MS)); /* No renewal/new START. */
    assert(!MotorDriver_PopWebPulseDiagnostic(&record));
    if (scenario == 0U) { web_until(start+BODY_WEB_MIN_PULSE_MS, true); }
    if (scenario == 1U) { assert(MotorDriver_ApplyWebOutput(0U, 0.0f, 0U)); }
    if (scenario == 2U) { assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS)); }
    if (scenario == 3U) { MotorDriver_DisableAll(); }
    if (scenario == 4U) { fake_tick = start+31U; MotorDriver_ResponseSafetyTick(fake_tick); }
    if (scenario == 5U) { Fault_Set(FAULT_EMERGENCY_STOP); MotorDriver_ResponseSafetyTick(fake_tick); }
    assert_off();
    assert(MotorDriver_PopWebPulseDiagnostic(&record));
    assert(record.reason == reasons[scenario] && record.pulse_id == 1U);
    assert(record.requested_ms == BODY_WEB_MIN_PULSE_MS && record.elapsed_ms == fake_tick-start);
    assert(record.time_ms == fake_tick && record.en_latch_mask == 0U && record.en_input_mask == 0U);
    for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
      assert(record.rpwm_compare[i] == 0U && record.lpwm_compare[i] == 0U);
    }
    MotorDriver_DisableAll(); /* Do not duplicate END. */
    assert(!MotorDriver_PopWebPulseDiagnostic(&record));
    assert(MotorDriver_GetWebPulseDiagnosticDropCount() == 0U);
  }
  reset_driver();
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  fake_tim1.BDTR = 0U; /* Read back broken output gate, not cached pwm_started. */
  assert(MotorDriver_ApplyWebOutput(9U, -0.4f, BODY_WEB_MIN_PULSE_MS));
  assert(MotorDriver_PopWebPulseDiagnostic(&record));
  assert(record.rpwm_ready_mask == 12U && record.lpwm_ready_mask == 12U);
  MotorDriver_DisableAll();
  assert(MotorDriver_PopWebPulseDiagnostic(&record));
  reset_driver();
  fake_tick = UINT32_MAX-10U;
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS));
  assert(MotorDriver_PopWebPulseDiagnostic(&record));
  uint32_t start = fake_tick;
  web_until(start+BODY_WEB_MIN_PULSE_MS, true);
  assert(MotorDriver_PopWebPulseDiagnostic(&record));
  assert(record.reason == MOTOR_WEB_PULSE_DEADLINE && record.elapsed_ms == BODY_WEB_MIN_PULSE_MS);
  reset_driver();
  for (unsigned i = 0U; i < 5U; ++i) { /* Queue full must NEVER block a stop. */
    fake_tick += 11000U;
    assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
    assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MIN_PULSE_MS));
    web_until(fake_tick+BODY_WEB_MIN_PULSE_MS, true); assert_off();
    MotorDriver_DisableAll();
  }
  assert(MotorDriver_GetWebPulseDiagnosticDropCount() == 3U);
  unsigned count = 0U;
  while (MotorDriver_PopWebPulseDiagnostic(&record)) { ++count; }
  assert(count == 7U);
}

static void off_cycle_until(uint32_t end)
{
  while ((int32_t)(end-fake_tick) > 0) {
    uint32_t step = end-fake_tick;
    if (step > 20U) { step = 20U; }
    fake_tick += step;
    assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  }
}

static void start_off_cycle_driver_pulse(void)
{
  assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  assert(!MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
  off_cycle_until(fake_tick+MotorDriver_GetOffCycleRestRemainingMs());
  assert(MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
}

static void test_off_cycle_fixed_single_pulses_and_gaps(void)
{
  reset_driver();
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0) {
    assert(!MotorDriver_BeginOffCycle(fake_tick, fake_tick));
    assert(!MotorDriver_StartOffCyclePulse(MOTOR_FL, true)); assert_off(); return;
  }
  Fault_Set(FAULT_ENCODER_DELTA_EXCEEDED); /* Remains report-only, never position feedback. */
  assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
  assert(!MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(!MotorDriver_BeginFeedbackWindow(1000U, fake_tick));
  for (unsigned step = 0U; step < 16U; ++step) {
    off_cycle_until(fake_tick+MotorDriver_GetOffCycleRestRemainingMs()-1U);
    assert_off(); assert(MotorDriver_GetOffCycleRestRemainingMs() == 1U);
    off_cycle_until(fake_tick+1U);
    MotorId id = (MotorId)((step % 8U)/2U);
    bool positive = (step % 2U) == 0U;
    assert(MotorDriver_StartOffCyclePulse(id, positive));
    uint32_t start = fake_tick;
    assert(fake_gpio.pins == (1U << (unsigned)id));
    assert(MotorDriver_GetState(id)->applied_command == (positive ? 0.4f : -0.4f));
    assert(!MotorDriver_StartOffCyclePulse(id, !positive)); /* Cannot renew/reverse live. */
    assert(!MotorDriver_StartResponsePulseMask(6U, 0.4f, 100U));
    off_cycle_until(start+199U);
    assert(MotorDriver_IsOffCycleOutputActive());
    off_cycle_until(start+200U); assert_off();
    assert(MotorDriver_IsOffCycleActive() && MotorDriver_GetOffCycleLastElapsedMs() == 200U);
    assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
    assert(MotorDriver_GetOffCyclePulseCount() == step+1U);
    assert(MotorDriver_GetWebWindowStarts() == 0U); /* ON PD budget/config is separate. */
  }
  MotorDriver_StopAll(); assert_off(); assert(!MotorDriver_IsOffCycleActive());
  assert(!MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));

  /* An OFF test ending live also enforces the normal ON direction-change rest. */
  reset_driver(); start_off_cycle_driver_pulse();
  MotorDriver_DisableAll();
  assert(MotorDriver_BeginWebControl(fake_tick, fake_tick, true));
  assert(MotorDriver_ApplyWebOutput(6U, 0.4f, BODY_WEB_MAX_PULSE_MS));
  assert_off(); assert(MotorDriver_GetWebRestRemainingMs() == BODY_WEB_COAST_MS);
  MotorDriver_DisableAll();

  for (unsigned failure = 0U; failure < 6U; ++failure) {
    reset_driver(); start_off_cycle_driver_pulse();
    if (failure == 0U) { fake_tick += 31U; MotorDriver_ResponseSafetyTick(fake_tick); }
    if (failure == 1U) { Fault_Set(FAULT_EMERGENCY_STOP); MotorDriver_ResponseSafetyTick(fake_tick); }
    if (failure == 2U) { assert(MotorDriver_SetDutyLimit(0.3f)); }
    if (failure == 3U) { MotorDriver_DisableAll(); }
    if (failure == 4U) { MotorDriver_Disable(MOTOR_FR); } /* General stop also revokes another motor's owner. */
    if (failure == 5U) { assert(!MotorDriver_SetDuty(MOTOR_RR, 0.1f)); }
    assert_off(); assert(!MotorDriver_IsOffCycleActive());
    assert(!MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  }
  for (unsigned race = 0U; race < 2U; ++race) {
    reset_driver(); assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
    off_cycle_until(fake_tick+5000U);
    if (race == 0U) { stop_in_delay = true; }
    else { fault_in_delay = FAULT_IMU_IO_ERROR; }
    assert(!MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
    assert_off(); assert(!MotorDriver_IsOffCycleActive());
  }
  reset_driver(); fake_tick = UINT32_MAX-5010U;
  assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  off_cycle_until(fake_tick+5000U);
  assert(MotorDriver_StartOffCyclePulse(MOTOR_RR, false));
  off_cycle_until(fake_tick+200U); assert_off();
  assert(MotorDriver_GetOffCycleLastElapsedMs() == 200U);
  assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U); /* Actual deadline crossed tick wrap. */
  MotorDriver_DisableAll();
}

static void test_off_cycle_command_pause_and_partial_segments(void)
{
  if (MOTOR_OFF_CYCLE_MODE == 0 || BODY_WEB_PD_MODE == 0) { return; }
  reset_driver(); start_off_cycle_driver_pulse();
  off_cycle_until(fake_tick+50U);
  off_cycle_command_ms = fake_tick-501U;
  MotorDriver_ResponseSafetyTick(fake_tick); /* IRQ stops PWM without a foreground task. */
  assert_off(); assert(MotorDriver_IsOffCycleActive() && MotorDriver_IsOffCyclePaused());
  assert(MotorDriver_GetOffCycleStopReason() == MOTOR_FEEDBACK_COMMAND_PAUSE);
  assert(MotorDriver_GetOffCycleLastElapsedMs() == 50U);
  assert(MotorDriver_GetOffCyclePauseCommandAgeMs() == 501U);
  assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
  assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  assert(MotorDriver_GetOffCycleRecoveryMs() == 0U && !MotorDriver_ResumeOffCycle());
  assert(!MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
  off_cycle_until(fake_tick+4999U);
  assert_off(); assert(!MotorDriver_ResumeOffCycle()); /* Qualification does not waive rest. */
  off_cycle_until(fake_tick+1U);
  assert(MotorDriver_ResumeOffCycle()); assert_off();
  assert(!MotorDriver_StartOffCyclePulseMs(MOTOR_FL, true, 0U));
  assert(!MotorDriver_StartOffCyclePulseMs(MOTOR_FL, true, 201U));
  assert(!MotorDriver_StartOffCyclePulseMs(MOTOR_COUNT, true, 150U));
  assert(MotorDriver_StartOffCyclePulseMs(MOTOR_FL, true, 150U));
  uint32_t start = fake_tick;
  off_cycle_until(start+149U); assert(MotorDriver_IsOffCycleOutputActive());
  off_cycle_until(start+150U); assert_off();
  assert(MotorDriver_GetOffCycleLastElapsedMs() == 150U);
  assert(MotorDriver_GetOffCycleRestRemainingMs() == 5000U);
  MotorWebPulseDiagnostic record;
  assert(MotorDriver_PopWebPulseDiagnostic(&record) && record.off_cycle && record.reason == MOTOR_WEB_PULSE_START);
  assert(record.requested_ms == 200U && record.en_latch_mask == 1U && record.rpwm_compare[0] == 400U);
  assert(MotorDriver_PopWebPulseDiagnostic(&record) && record.off_cycle && record.reason == MOTOR_WEB_PULSE_STALE);
  assert(record.elapsed_ms == 50U && record.en_latch_mask == 0U && record.rpwm_compare[0] == 0U);
  assert(MotorDriver_PopWebPulseDiagnostic(&record) && record.requested_ms == 150U);
  assert(MotorDriver_PopWebPulseDiagnostic(&record) && record.elapsed_ms == 150U && record.reason == MOTOR_WEB_PULSE_DEADLINE);
  MotorDriver_DisableAll();

  /* Another age gap in IRQ must reset recovery even if foreground only sees
   * a fresh replacement. Exercise the clock across UINT32 tick wrap. */
  reset_driver(); fake_tick = UINT32_MAX-10700U;
  start_off_cycle_driver_pulse(); off_cycle_until(fake_tick+200U);
  off_cycle_until(fake_tick+5000U); /* No remaining rest, test recovery alone. */
  off_cycle_command_ms = fake_tick-501U; MotorDriver_ResponseSafetyTick(fake_tick);
  assert_off(); assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  off_cycle_until(fake_tick+990U);
  assert(MotorDriver_GetOffCycleRecoveryMs() == 990U); /* Recovery crossed tick wrap. */
  off_cycle_command_ms = fake_tick-501U; MotorDriver_ResponseSafetyTick(fake_tick);
  assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  assert(MotorDriver_GetOffCycleRecoveryMs() == 0U);
  off_cycle_until(fake_tick+999U); assert(!MotorDriver_ResumeOffCycle());
  off_cycle_until(fake_tick+1U); assert(MotorDriver_ResumeOffCycle()); assert_off();
  MotorDriver_DisableAll();

  reset_driver(); assert(MotorDriver_BeginOffCycle(fake_tick, fake_tick));
  off_cycle_until(fake_tick+5000U);
  assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick-500U));
  assert(!MotorDriver_StartOffCyclePulse(MOTOR_FL, true)); /* Age becomes 501 in EN settle. */
  assert_off(); assert(MotorDriver_IsOffCyclePaused() && MotorDriver_GetOffCyclePulseCount() == 0U);
  assert(MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
  off_cycle_until(fake_tick+1000U); assert(MotorDriver_ResumeOffCycle()); assert_off();
  assert(MotorDriver_StartOffCyclePulse(MOTOR_FL, true));
  off_cycle_until(fake_tick+200U); assert_off(); MotorDriver_DisableAll();

  for (unsigned stop = 0U; stop < 3U; ++stop) {
    reset_driver(); start_off_cycle_driver_pulse();
    off_cycle_command_ms = fake_tick-501U; MotorDriver_ResponseSafetyTick(fake_tick);
    assert(MotorDriver_IsOffCyclePaused());
    if (stop == 0U) { MotorDriver_DisableAll(); }
    if (stop == 1U) { Fault_Set(FAULT_EMERGENCY_STOP); MotorDriver_ResponseSafetyTick(fake_tick); }
    if (stop == 2U) { fake_tick += 31U; MotorDriver_ResponseSafetyTick(fake_tick); }
    assert_off(); assert(!MotorDriver_IsOffCycleActive() && !MotorDriver_IsOffCyclePaused());
    assert(!MotorDriver_OffCycleHeartbeat(fake_tick, fake_tick));
    assert(!MotorDriver_ResumeOffCycle());
  }
}

int main(void)
{
  test_locked_and_rejected();
  test_off_cycle_fixed_single_pulses_and_gaps();
  test_off_cycle_command_pause_and_partial_segments();
  test_web_pulse_diagnostics();
  if (MOTOR_RESPONSE_TEST_MODE == 0)
  {
    assert(!MotorDriver_StartResponsePulse(MOTOR_FL, 0.10f, 50U));
    assert_off();
    puts("response disabled: all outputs OFF");
    test_web_owner_guarded_pulses();
    return 0;
  }
  test_deadline_signs_and_exclusivity();
  test_allowed_pairs();
  test_runtime_cap_matches_response_configuration();
  test_fault_scope();
  test_preparation_races_and_stop();
  test_feedback_window_budget_and_revocation();
  test_web_owner_guarded_pulses();
  puts("motor response guard tests passed (mock hardware only)");
  return 0;
}
