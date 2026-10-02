#include "app_main.h"

#include "app_config.h"
#include "commissioning.h"
#include "control.h"
#include "debug_cli.h"
#include "debug_log.h"
#include "encoder.h"
#include "fault.h"
#include "imu_shadow.h"
#include "main.h"
#include "motor.h"
#include "mpu6050.h"
#include "uno_uart.h"

#if MOTOR_STANDALONE_CYCLE_MODE != 0
#include <string.h>

volatile MotorCycleSnapshot g_motor_cycle;
static AppState app_state = APP_STATE_BOOT;
static uint32_t cycle_reset_status, cycle_last_task_ms, cycle_interval_us, cycle_overruns;
static bool cycle_pulse_seen;
static const char * const cycle_names[MOTOR_COUNT] = { "FL", "FR", "RL", "RR" };
enum { CYCLE_STOP_NONE, CYCLE_STOP_INIT, CYCLE_STOP_DRIVER, CYCLE_STOP_EXTERNAL, CYCLE_STOP_WATCHDOG };

void App_SetResetStatus(uint32_t reset_status) { cycle_reset_status = reset_status; }

static void App_StopMotorCycle(uint32_t reason)
{
  MotorFeedbackStop driver_reason = MotorDriver_GetStandaloneStopReason();
  g_motor_cycle.enabled = 0U; g_motor_cycle.stopped = 1U; g_motor_cycle.stop_reason = reason;
  cycle_pulse_seen = false;
  MotorDriver_DisableAll(); /* Hardware OFF before diagnostics; never re-arm from App_Task. */
  app_state = reason == CYCLE_STOP_EXTERNAL && MotorDriver_StandaloneBlockingFaults() == 0U ?
      APP_STATE_DISARMED : APP_STATE_FAULT;
  DebugLog_Printf("#MOTORCYCLE,stopped,reason=%lu,driver_reason=%u,fault=0x%08lx,outputs_off=1,restart_required=1,task_auto_rearm=0\r\n",
      (unsigned long)reason, (unsigned)driver_reason, (unsigned long)Fault_GetFlags());
}

void App_PrintMotorCycleStatus(void)
{
  DebugLog_Printf("#MOTORCYCLE,status,enabled=%lu,stopped=%lu,step=%lu,cycles=%lu,pulses=%lu,reason=%lu,owner=%u,output=%u,wait_ms=%lu,fault=0x%08lx,reset=0x%08lx,web_commands_ignored=1,IMU_required=0,encoder_feedback=0\r\n",
      (unsigned long)g_motor_cycle.enabled, (unsigned long)g_motor_cycle.stopped,
      (unsigned long)(g_motor_cycle.step+1U), (unsigned long)g_motor_cycle.cycles,
      (unsigned long)g_motor_cycle.pulses, (unsigned long)g_motor_cycle.stop_reason,
      MotorDriver_IsStandaloneActive(), MotorDriver_IsStandaloneOutputActive(),
      (unsigned long)MotorDriver_GetStandaloneRestMs(), (unsigned long)Fault_GetFlags(),
      (unsigned long)g_motor_cycle.reset_status);
}

static void App_MotorCycleOutputDiagnostics(void)
{
  MotorWebPulseDiagnostic record;
  if (!MotorDriver_AreAllDisabled() || DebugLog_GetFreeByteCount() < 1200U ||
      !MotorDriver_PopWebPulseDiagnostic(&record)) { return; }
  DebugLog_Printf("#MOTORCYCLE,output,stage=%s,id=%lu,t_ms=%lu,requested_ms=%lu,elapsed_ms=%lu,mask=%u,duty_permille=%ld,reason=%u,en_latch=%u,en_input=%u,measurement=REGISTERS_SOFTWARE_TICKS\r\n",
      record.reason == MOTOR_WEB_PULSE_START ? "START" : "END", (unsigned long)record.pulse_id,
      (unsigned long)record.time_ms, (unsigned long)record.requested_ms, (unsigned long)record.elapsed_ms,
      record.mask, (long)record.duty_permille, (unsigned)record.reason, record.en_latch_mask, record.en_input_mask);
  for (unsigned i = 0U; i < MOTOR_COUNT; ++i) {
    DebugLog_Printf("#MOTORCYCLE,pwm,stage=%s,id=%lu,motor=%s,r_ccr=%lu,l_ccr=%lu,r_arr=%lu,l_arr=%lu\r\n",
        record.reason == MOTOR_WEB_PULSE_START ? "START" : "END", (unsigned long)record.pulse_id,
        cycle_names[i], (unsigned long)record.rpwm_compare[i], (unsigned long)record.lpwm_compare[i],
        (unsigned long)record.rpwm_arr[i], (unsigned long)record.lpwm_arr[i]);
  }
}

void App_Init(void)
{
  app_state = APP_STATE_INIT;
  memset((void *)&g_motor_cycle, 0, sizeof(g_motor_cycle));
  g_motor_cycle.reset_status = cycle_reset_status;
  cycle_pulse_seen = false; cycle_interval_us = cycle_overruns = 0U;
  Fault_Init(); DebugLog_Init();
  bool ready = MotorDriver_Init();
  ready = MotorDriver_SetDutyLimit(MOTOR_MAX_DUTY_DEFAULT) && ready;
  ready = MotorDriver_StartPwm() && ready;
  MotorDriver_DisableAll();
  Control_Init(); /* Wire mode/target fields only; Control_Update is never called. */
  (void)DebugCLI_Init();
  (void)UNO_UART_Init(); /* Optional telemetry; no RX command is a motor prerequisite. */
  cycle_last_task_ms = HAL_GetTick();
  DebugLog_Write("#MOTORCYCLE,firmware=2026-10-01-motor-only-v1,auto_start=1,sequence=FL/FR/RL/RR,CCW_then_CW=1,duty_permille=400,pulse_ms=200,all_action_gap_ms=5000,boot_delay_ms=5000,PD=OFF,IMU=NOT_USED,web_ON_OFF=IGNORED,endstop_verified=0\r\n");
  if (!ready) {
    Fault_Set(FAULT_MOTOR_INIT_FAILED); App_StopMotorCycle(CYCLE_STOP_INIT); return;
  }
  if ((cycle_reset_status & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) != 0U) {
    App_StopMotorCycle(CYCLE_STOP_WATCHDOG); return; /* A stalled controller must not auto-repeat after reset. */
  }
  if (!MotorDriver_BeginStandaloneCycle()) { App_StopMotorCycle(CYCLE_STOP_INIT); return; }
  g_motor_cycle.enabled = 1U; app_state = APP_STATE_ARMED;
  DebugLog_Write("#MOTORCYCLE,initialized,outputs_off=1,first_motor=FL,wait_ms=5000,no_command_required=1\r\n");
}

void App_Task(void)
{
  DebugCLI_Task();
  UNO_UART_Task();
  uint32_t now = HAL_GetTick(), elapsed = now-cycle_last_task_ms;
  cycle_last_task_ms = now;
  cycle_interval_us = elapsed > UINT32_MAX/1000U ? UINT32_MAX : elapsed*1000U;
  if (elapsed > MOTOR_STANDALONE_HEARTBEAT_MS && cycle_overruns != UINT32_MAX) { ++cycle_overruns; }
  if (g_motor_cycle.enabled != 0U) {
    if (!MotorDriver_StandaloneHeartbeat()) { App_StopMotorCycle(CYCLE_STOP_DRIVER); }
    else {
      if (cycle_pulse_seen && !MotorDriver_IsStandaloneOutputActive()) {
        cycle_pulse_seen = false;
        DebugLog_Printf("#MOTORCYCLE,pulse_end,step=%lu,elapsed_ms=%lu,outputs_off=1,wait_ms=%lu\r\n",
            (unsigned long)(g_motor_cycle.step+1U), (unsigned long)MotorDriver_GetStandaloneLastElapsedMs(),
            (unsigned long)MotorDriver_GetStandaloneRestMs());
        g_motor_cycle.step = (g_motor_cycle.step+1U) % (2U*MOTOR_COUNT);
        if (g_motor_cycle.step == 0U && g_motor_cycle.cycles != UINT32_MAX) { ++g_motor_cycle.cycles; }
      }
      if (!cycle_pulse_seen && MotorDriver_GetStandaloneRestMs() == 0U) {
        MotorId id = (MotorId)(g_motor_cycle.step/2U);
        bool positive = (g_motor_cycle.step % 2U) == 0U;
        if (!MotorDriver_StartStandalonePulse(id, positive)) { App_StopMotorCycle(CYCLE_STOP_DRIVER); }
        else {
          cycle_pulse_seen = true;
          if (g_motor_cycle.pulses != UINT32_MAX) { ++g_motor_cycle.pulses; }
        }
      }
    }
  }
  App_MotorCycleOutputDiagnostics(); /* Formatting only while every output is OFF. */
}

void App_RunOnce(void) { App_Task(); }
void App_OnControlTimerElapsed(void) { }
AppState App_GetState(void) { return app_state; }
bool App_Arm(void) { return false; }
void App_Disarm(void) { App_StopMotorCycle(CYCLE_STOP_EXTERNAL); }
void App_EmergencyStop(void) { Fault_Set(FAULT_EMERGENCY_STOP); App_StopMotorCycle(CYCLE_STOP_EXTERNAL); }
bool App_ClearFault(void) { return false; } /* Power cycle, never automatic restart on clear. */
void App_ConfirmEncoderZero(void) { }
bool App_IsEncoderZeroConfirmed(void) { return false; }
uint32_t App_GetControlOverrunCount(void) { return cycle_overruns; }
uint32_t App_GetLastControlIntervalUs(void) { return cycle_interval_us; }

#else /* Archived control profile, not executed in the motor-only upload. */

void App_SetResetStatus(uint32_t reset_status) { (void)reset_status; }
void App_PrintMotorCycleStatus(void) { DebugLog_Write("ERR standalone cycle is disabled\r\n"); }

static AppState app_state = APP_STATE_BOOT;
static uint32_t last_monitor_ms;
static uint32_t last_sample_ms;
static uint32_t last_retry_ms;
static uint32_t last_motor_update_ms;
static uint32_t last_shadow_update_ms;
static uint32_t last_control_interval_us;
static uint32_t control_overrun_count;
static bool encoder_zero_confirmed;
static bool imu_ready;
static bool actuators_ready;
static bool active_enabled;

typedef enum
{
  RL_BENCH_WAIT_START = 0,
  RL_BENCH_MOVE_FIRST_POSITIVE,
  RL_BENCH_PAUSE_BEFORE_NEGATIVE,
  RL_BENCH_MOVE_NEGATIVE,
  RL_BENCH_PAUSE_BEFORE_POSITIVE,
  RL_BENCH_MOVE_POSITIVE,
  RL_BENCH_FAULT
} RlBenchState;

static RlBenchState rl_bench_state;
static uint32_t rl_bench_state_tick;
static bool rl_bench_coast_applied;
static bool rl_bench_imu_confirmed;

typedef enum
{
  MOTOR_SEQUENCE_WAIT_START = 0,
  MOTOR_SEQUENCE_DRIVE,
  MOTOR_SEQUENCE_STOP_GAP,
  MOTOR_SEQUENCE_COMPLETE,
  MOTOR_SEQUENCE_FAULT
} MotorSequenceState;

typedef struct
{
  MotorId first_motor;
  MotorId second_motor;
  float duty;
  const char *name;
} MotorSequenceStep;

static const MotorSequenceStep motor_sequence_steps[] =
{
  { MOTOR_FL, MOTOR_COUNT,  MOTOR_SEQUENCE_DUTY,  "FL" },
  { MOTOR_FR, MOTOR_COUNT,  MOTOR_SEQUENCE_DUTY,  "FR" },
  { MOTOR_RL, MOTOR_COUNT,  MOTOR_SEQUENCE_DUTY,  "RL" },
  { MOTOR_RR, MOTOR_COUNT,  MOTOR_SEQUENCE_DUTY,  "RR" },
  { MOTOR_FL, MOTOR_RR,    -MOTOR_SEQUENCE_DUTY,  "FL+RR" },
  { MOTOR_FR, MOTOR_RL,    -MOTOR_SEQUENCE_DUTY,  "FR+RL" }
};

#define MOTOR_SEQUENCE_STEP_COUNT \
  ((uint32_t)(sizeof(motor_sequence_steps) / sizeof(motor_sequence_steps[0])))

static MotorSequenceState motor_sequence_state;
static uint32_t motor_sequence_state_tick;
static uint32_t motor_sequence_step_index;
static bool motor_sequence_imu_confirmed;
static int64_t motor_sequence_encoder_start[MOTOR_COUNT];
static int64_t motor_sequence_quiet_start[MOTOR_COUNT];

#define STANDARD_GRAVITY_MPS2_PER_MG            0.00980665f
#define RADIANS_PER_SECOND_PER_MDPS              0.00001745329252f

static void App_SetDisarmed(void)
{
  bool was_active = active_enabled;

  active_enabled = false;
  if (COMMISSIONING_MODE != 0) { Commissioning_Stop(); }
  MotorDriver_DisableAll();
  Control_OnDisarm();
  if (!Fault_HasCritical())
  {
    app_state = APP_STATE_DISARMED;
  }
  else
  {
    app_state = APP_STATE_FAULT;
  }
  if (was_active)
  {
    DebugLog_Write("[ACTIVE] OFF; all four motors disabled\r\n");
  }
  if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    motor_sequence_state = MOTOR_SEQUENCE_COMPLETE;
    motor_sequence_state_tick = HAL_GetTick();
    DebugLog_Write(
        "[MOTOR SEQUENCE] stopped; reset or clear faults to run again\r\n");
  }
  else if (RL_BENCH_TEST_MODE != 0)
  {
    rl_bench_state = RL_BENCH_WAIT_START;
    rl_bench_state_tick = HAL_GetTick();
    rl_bench_coast_applied = true;
    encoder_zero_confirmed = false;
    DebugLog_Write("[RL BENCH] stopped; restart delay reset to 10 seconds\r\n");
  }
}

static bool App_InitializeActuators(void)
{
  bool success;

  success = MotorDriver_Init();
  /* Match the driver's mode-specific cap; legacy commissioning is only 30%. */
  success = MotorDriver_SetDutyLimit(MOTOR_MAX_DUTY_DEFAULT) && success;
  success = MotorDriver_StartPwm() && success;
  Encoder_Init();
  success = Encoder_StartAll() && success;
  Control_Init();
  MotorDriver_DisableAll();

  if (!success)
  {
    Fault_Set(FAULT_MOTOR_INIT_FAILED);
    DebugLog_Printf("[ACTIVE] actuator initialization failed faults=0x%08lX\r\n",
                    (unsigned long)Fault_GetFlags());
    return false;
  }
  if (COMMISSIONING_MODE != 0)
  {
    DebugLog_Write("[RUNTIME] final chassis PD ready; boot/OFF outputs disabled, explicit OFF then ON, max two motors\r\n");
  }
  else if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    DebugLog_Write(
        "[MOTOR SEQUENCE] actuators ready: 6 stages, max duty=30%, max 2 motors\r\n");
  }
  else if (RL_BENCH_TEST_MODE != 0)
  {
    DebugLog_Write(
        "[RL BENCH] actuators ready: RL only, max duty=50%, FL/FR/RR OFF\r\n");
  }
  else
  {
    DebugLog_Write(
        "[ACTIVE DEMO] actuators ready: FL+FR only, max duty=30%, default OFF\r\n");
  }
  return true;
}

static void App_RlBenchEnterFault(FaultFlag fault,
                                  const char *reason,
                                  int64_t position)
{
  MotorDriver_DisableAll();
  Fault_Set(fault);
  rl_bench_state = RL_BENCH_FAULT;
  app_state = APP_STATE_FAULT;
  DebugLog_Printf(
      "[RL BENCH] FAULT: %s position=%ld faults=0x%08lX; all motors OFF\r\n",
      reason,
      (long)position,
      (unsigned long)Fault_GetFlags());
}

static bool App_RlBenchStartMove(float duty,
                                 RlBenchState move_state,
                                 uint32_t now)
{
  MotorDriver_DisableAll();
  if (!MotorDriver_Enable(MOTOR_RL) ||
      !MotorDriver_SetDuty(MOTOR_RL, duty))
  {
    App_RlBenchEnterFault(FAULT_INVALID_MOTOR_COMMAND,
                          "could not enable RL",
                          Encoder_GetRelativeCount(MOTOR_RL));
    return false;
  }

  rl_bench_state = move_state;
  rl_bench_state_tick = now;
  rl_bench_coast_applied = false;
  app_state = APP_STATE_ARMED;
  DebugLog_Printf("[RL BENCH] drive RL duty=%s50%% position=%ld\r\n",
                  (duty < 0.0f) ? "-" : "+",
                  (long)Encoder_GetRelativeCount(MOTOR_RL));
  return true;
}

static void App_RlBenchEnterPause(RlBenchState pause_state,
                                  uint32_t now,
                                  int64_t position)
{
  MotorDriver_Stop(MOTOR_RL);
  rl_bench_state = pause_state;
  rl_bench_state_tick = now;
  rl_bench_coast_applied = false;
  app_state = APP_STATE_DISARMED;
  DebugLog_Printf(
      "[RL BENCH] endpoint position=%ld; zero PWM 50ms, pause 750ms\r\n",
      (long)position);
}

static void App_RlBenchPauseTask(uint32_t now, bool next_is_positive)
{
  uint32_t elapsed = now - rl_bench_state_tick;

  if (!rl_bench_coast_applied && (elapsed >= RL_BENCH_ZERO_PWM_MS))
  {
    MotorDriver_Disable(MOTOR_RL);
    rl_bench_coast_applied = true;
  }
  if (elapsed >= RL_BENCH_PAUSE_MS)
  {
    (void)App_RlBenchStartMove(
        next_is_positive ? RL_BENCH_DUTY : -RL_BENCH_DUTY,
        next_is_positive ? RL_BENCH_MOVE_POSITIVE : RL_BENCH_MOVE_NEGATIVE,
        now);
  }
}

static void App_RlBenchTask(uint32_t now)
{
  int64_t position;

  if (!actuators_ready || Fault_HasCritical())
  {
    MotorDriver_DisableAll();
    if (rl_bench_state != RL_BENCH_FAULT)
    {
      rl_bench_state = RL_BENCH_FAULT;
      app_state = APP_STATE_FAULT;
      DebugLog_Printf(
          "[RL BENCH] blocked by initialization/critical fault=0x%08lX\r\n",
          (unsigned long)Fault_GetFlags());
    }
    return;
  }

  position = Encoder_GetRelativeCount(MOTOR_RL);

  switch (rl_bench_state)
  {
    case RL_BENCH_WAIT_START:
      MotorDriver_DisableAll();
      if ((now - rl_bench_state_tick) >= RL_BENCH_START_DELAY_MS)
      {
        Encoder_ZeroAll();
        encoder_zero_confirmed = true;
        DebugLog_Write(
            "[RL BENCH] 10-second delay complete; encoders zeroed\r\n");
        (void)App_RlBenchStartMove(
            RL_BENCH_DUTY, RL_BENCH_MOVE_FIRST_POSITIVE, now);
      }
      break;

    case RL_BENCH_MOVE_FIRST_POSITIVE:
      if ((now - rl_bench_state_tick) >= RL_BENCH_MOVE_MS)
      {
        App_RlBenchEnterPause(
            RL_BENCH_PAUSE_BEFORE_NEGATIVE, now, position);
      }
      break;

    case RL_BENCH_PAUSE_BEFORE_NEGATIVE:
      App_RlBenchPauseTask(now, false);
      break;

    case RL_BENCH_MOVE_NEGATIVE:
      if ((now - rl_bench_state_tick) >= RL_BENCH_MOVE_MS)
      {
        App_RlBenchEnterPause(
            RL_BENCH_PAUSE_BEFORE_POSITIVE, now, position);
      }
      break;

    case RL_BENCH_PAUSE_BEFORE_POSITIVE:
      App_RlBenchPauseTask(now, true);
      break;

    case RL_BENCH_MOVE_POSITIVE:
      if ((now - rl_bench_state_tick) >= RL_BENCH_MOVE_MS)
      {
        App_RlBenchEnterPause(
            RL_BENCH_PAUSE_BEFORE_NEGATIVE, now, position);
      }
      break;

    case RL_BENCH_FAULT:
    default:
      MotorDriver_DisableAll();
      app_state = APP_STATE_FAULT;
      break;
  }
}

static void App_MotorSequenceEnterFault(FaultFlag fault, const char *reason)
{
  MotorDriver_DisableAll();
  Fault_Set(fault);
  motor_sequence_state = MOTOR_SEQUENCE_FAULT;
  app_state = APP_STATE_FAULT;
  DebugLog_Printf(
      "[MOTOR SEQUENCE] FAULT: %s faults=0x%08lX; all motors OFF\r\n",
      reason,
      (unsigned long)Fault_GetFlags());
}

static bool App_MotorSequenceStartStep(uint32_t now)
{
  const MotorSequenceStep *step;
  bool success;
  uint32_t index;

  if (motor_sequence_step_index >= MOTOR_SEQUENCE_STEP_COUNT)
  {
    App_MotorSequenceEnterFault(FAULT_INTERNAL_STATE,
                                "invalid sequence step index");
    return false;
  }

  step = &motor_sequence_steps[motor_sequence_step_index];
  MotorDriver_DisableAll();
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    motor_sequence_encoder_start[index] =
        Encoder_GetRelativeCount((MotorId)index);
  }

  success = MotorDriver_Enable(step->first_motor);
  if (success && (step->second_motor != MOTOR_COUNT))
  {
    success = MotorDriver_Enable(step->second_motor);
  }
  if (success)
  {
    success = MotorDriver_SetDuty(step->first_motor, step->duty);
  }
  if (success && (step->second_motor != MOTOR_COUNT))
  {
    success = MotorDriver_SetDuty(step->second_motor, step->duty);
  }
  if (!success)
  {
    App_MotorSequenceEnterFault(FAULT_INVALID_MOTOR_COMMAND,
                                "could not enable requested motor set");
    return false;
  }

  motor_sequence_state = MOTOR_SEQUENCE_DRIVE;
  motor_sequence_state_tick = now;
  app_state = APP_STATE_ARMED;
  DebugLog_Printf(
      "[MOTOR SEQUENCE] step %lu/%lu %s logical duty=%s30%% for 250ms\r\n",
      (unsigned long)(motor_sequence_step_index + 1U),
      (unsigned long)MOTOR_SEQUENCE_STEP_COUNT,
      step->name,
      (step->duty < 0.0f) ? "-" : "+");
  return true;
}

static void App_MotorSequenceFinishStep(uint32_t now)
{
  const MotorSequenceStep *step;

  if (motor_sequence_step_index >= MOTOR_SEQUENCE_STEP_COUNT)
  {
    App_MotorSequenceEnterFault(FAULT_INTERNAL_STATE,
                                "invalid completed step index");
    return;
  }
  step = &motor_sequence_steps[motor_sequence_step_index];

  MotorDriver_DisableAll();
  DebugLog_Printf(
      "[MOTOR SEQUENCE] step %lu/%lu %s complete; encoder delta FL=%ld FR=%ld RL=%ld RR=%ld\r\n",
      (unsigned long)(motor_sequence_step_index + 1U),
      (unsigned long)MOTOR_SEQUENCE_STEP_COUNT,
      step->name,
      (long)(Encoder_GetRelativeCount(MOTOR_FL) -
             motor_sequence_encoder_start[MOTOR_FL]),
      (long)(Encoder_GetRelativeCount(MOTOR_FR) -
             motor_sequence_encoder_start[MOTOR_FR]),
      (long)(Encoder_GetRelativeCount(MOTOR_RL) -
             motor_sequence_encoder_start[MOTOR_RL]),
      (long)(Encoder_GetRelativeCount(MOTOR_RR) -
             motor_sequence_encoder_start[MOTOR_RR]));

  ++motor_sequence_step_index;
  motor_sequence_state_tick = now;
  app_state = APP_STATE_DISARMED;
  if (motor_sequence_step_index >= MOTOR_SEQUENCE_STEP_COUNT)
  {
    motor_sequence_state = MOTOR_SEQUENCE_COMPLETE;
    DebugLog_Write(
        "[MOTOR SEQUENCE] COMPLETE: exactly 6 stages finished; all motors OFF until reset or explicit clear\r\n");
  }
  else
  {
    motor_sequence_state = MOTOR_SEQUENCE_STOP_GAP;
    DebugLog_Write("[MOTOR SEQUENCE] all motors OFF for 1000ms\r\n");
  }
}

static void App_MotorSequenceTask(uint32_t now)
{
  uint32_t index;

  if (!actuators_ready)
  {
    MotorDriver_DisableAll();
    if (motor_sequence_state != MOTOR_SEQUENCE_FAULT)
    {
      App_MotorSequenceEnterFault(
          FAULT_MOTOR_INIT_FAILED,
          "actuator initialization incomplete");
    }
    return;
  }
  if (Fault_HasCritical())
  {
    MotorDriver_DisableAll();
    if (motor_sequence_state != MOTOR_SEQUENCE_FAULT)
    {
      motor_sequence_state = MOTOR_SEQUENCE_FAULT;
      app_state = APP_STATE_FAULT;
      DebugLog_Printf(
          "[MOTOR SEQUENCE] blocked by critical fault=0x%08lX; all motors OFF\r\n",
          (unsigned long)Fault_GetFlags());
    }
    return;
  }

  switch (motor_sequence_state)
  {
    case MOTOR_SEQUENCE_WAIT_START:
      MotorDriver_DisableAll();
      if ((now - motor_sequence_state_tick) >= MOTOR_SEQUENCE_BOOT_DELAY_MS)
      {
        int64_t drift[MOTOR_COUNT];
        bool quiet = true;

        for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
        {
          drift[index] = Encoder_GetRelativeCount((MotorId)index) -
              motor_sequence_quiet_start[index];
          if ((drift[index] > MOTOR_SEQUENCE_MAX_OFF_DRIFT_COUNTS) ||
              (drift[index] < -MOTOR_SEQUENCE_MAX_OFF_DRIFT_COUNTS))
          {
            quiet = false;
          }
        }
        DebugLog_Printf(
            "[ENCODER QUIET] motors-OFF drift before zero FL=%ld FR=%ld RL=%ld RR=%ld\r\n",
            (long)drift[MOTOR_FL],
            (long)drift[MOTOR_FR],
            (long)drift[MOTOR_RL],
            (long)drift[MOTOR_RR]);
        if (!quiet)
        {
          App_MotorSequenceEnterFault(
              FAULT_ENCODER_DELTA_EXCEEDED,
              "encoder count changed with all motors OFF");
          return;
        }
        Encoder_ZeroAll();
        encoder_zero_confirmed = true;
        motor_sequence_step_index = 0U;
        DebugLog_Write(
            "[MOTOR SEQUENCE] 5-second delay complete; encoders zeroed\r\n");
        (void)App_MotorSequenceStartStep(now);
      }
      break;

    case MOTOR_SEQUENCE_DRIVE:
      if ((now - motor_sequence_state_tick) >= MOTOR_SEQUENCE_RUN_MS)
      {
        App_MotorSequenceFinishStep(now);
      }
      break;

    case MOTOR_SEQUENCE_STOP_GAP:
      MotorDriver_DisableAll();
      if ((now - motor_sequence_state_tick) >= MOTOR_SEQUENCE_STOP_GAP_MS)
      {
        (void)App_MotorSequenceStartStep(now);
      }
      break;

    case MOTOR_SEQUENCE_COMPLETE:
      MotorDriver_DisableAll();
      app_state = APP_STATE_DISARMED;
      break;

    case MOTOR_SEQUENCE_FAULT:
      MotorDriver_DisableAll();
      app_state = APP_STATE_FAULT;
      break;

    default:
      App_MotorSequenceEnterFault(FAULT_INTERNAL_STATE,
                                  "invalid sequence state");
      break;
  }
}

static void App_PrintImu(const Mpu6050Sample *sample)
{
  DebugLog_Printf(
      "[MPU6050] t=%lu A_mg=[%ld,%ld,%ld] G_mdps=[%ld,%ld,%ld]\r\n",
      (unsigned long)sample->timestamp_ms,
      (long)sample->accel_mg[0],
      (long)sample->accel_mg[1],
      (long)sample->accel_mg[2],
      (long)sample->gyro_mdps[0],
      (long)sample->gyro_mdps[1],
      (long)sample->gyro_mdps[2]);
}

static bool App_TryInitializeImu(void)
{
  Mpu6050Sample first_sample;

  Fault_Clear(FAULT_IMU_INIT_FAILED);
  Fault_Clear(FAULT_IMU_IO_ERROR);

  if (!MPU6050_Init())
  {
    imu_ready = false;
    app_state = APP_STATE_FAULT;
    DebugLog_Printf(
        "[MPU6050] INIT FAIL: WHO_AM_I=0x%02X expected=0x68 faults=0x%08lX\r\n",
        (unsigned int)MPU6050_GetWhoAmI(),
        (unsigned long)Fault_GetFlags());
    return false;
  }

  if (!MPU6050_ReadSample(&first_sample) || !first_sample.valid)
  {
    imu_ready = false;
    Fault_Set(FAULT_IMU_IO_ERROR);
    app_state = APP_STATE_FAULT;
    DebugLog_Write(
        "[MPU6050] initialized but first sample invalid; actuators remain OFF\r\n");
    return false;
  }

  imu_ready = true;
  last_monitor_ms = HAL_GetTick();
  last_sample_ms = last_monitor_ms;
  if (!Fault_HasCritical()) { app_state = APP_STATE_DISARMED; }
  DebugLog_Printf(
      "[MPU6050] READY: WHO_AM_I=0x%02X address=0x68 PA5=SCL PA7=SDA\r\n",
      (unsigned int)MPU6050_GetWhoAmI());
  return true;
}

static void App_RlBenchResetForImu(uint32_t now)
{
  MotorDriver_DisableAll();
  rl_bench_state = RL_BENCH_WAIT_START;
  rl_bench_state_tick = now;
  rl_bench_coast_applied = true;
  rl_bench_imu_confirmed = false;
  encoder_zero_confirmed = false;
}

static void App_MotorSequenceResetForImu(uint32_t now)
{
  uint32_t index;

  MotorDriver_DisableAll();
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    motor_sequence_quiet_start[index] =
        Encoder_GetRelativeCount((MotorId)index);
  }
  motor_sequence_state = MOTOR_SEQUENCE_WAIT_START;
  motor_sequence_state_tick = now;
  motor_sequence_step_index = 0U;
  motor_sequence_imu_confirmed = false;
  encoder_zero_confirmed = false;
}

static bool App_MotorSequenceImuGate(uint32_t now)
{
  Mpu6050Sample sample;

  if (!imu_ready)
  {
    MotorDriver_DisableAll();
    if ((now - last_retry_ms) >= MPU6050_RETRY_PERIOD_MS)
    {
      last_retry_ms = now;
      if (App_TryInitializeImu())
      {
        if (!actuators_ready)
        {
          actuators_ready = App_InitializeActuators();
          MotorDriver_DisableAll();
        }
        DebugLog_Write(
            "[MOTOR SEQUENCE] MPU initialized; waiting for current valid sample\r\n");
      }
    }
    return false;
  }

  if ((now - last_sample_ms) < ACTIVE_CONTROL_PERIOD_MS)
  {
    return motor_sequence_imu_confirmed;
  }

  last_sample_ms = now;
  if (!MPU6050_ReadSample(&sample) || !sample.valid)
  {
    MotorDriver_DisableAll();
    Fault_Set(FAULT_IMU_IO_ERROR);
    imu_ready = false;
    last_retry_ms = now;
    motor_sequence_imu_confirmed = false;
    motor_sequence_state = MOTOR_SEQUENCE_FAULT;
    encoder_zero_confirmed = false;
    app_state = APP_STATE_FAULT;
    DebugLog_Printf(
        "[MOTOR SEQUENCE] MPU read lost faults=0x%08lX; latched OFF until reset or clear\r\n",
        (unsigned long)Fault_GetFlags());
    return false;
  }

  if ((now - last_monitor_ms) >= MPU6050_MONITOR_PERIOD_MS)
  {
    last_monitor_ms = now;
    App_PrintImu(&sample);
  }

  if (!motor_sequence_imu_confirmed &&
      (motor_sequence_state != MOTOR_SEQUENCE_FAULT) &&
      (motor_sequence_state != MOTOR_SEQUENCE_COMPLETE))
  {
    App_MotorSequenceResetForImu(now);
    motor_sequence_imu_confirmed = true;
    app_state = APP_STATE_DISARMED;
    DebugLog_Write(
        "[MOTOR SEQUENCE] valid MPU sample confirmed; 5-second delay begins\r\n");
  }
  return true;
}

static bool App_RlBenchImuGate(uint32_t now)
{
  Mpu6050Sample sample;

  if (!imu_ready)
  {
    MotorDriver_DisableAll();
    if ((now - last_retry_ms) >= MPU6050_RETRY_PERIOD_MS)
    {
      last_retry_ms = now;
      if (App_TryInitializeImu())
      {
        DebugLog_Write(
            "[RL BENCH] MPU initialized; waiting for first valid sample\r\n");
      }
    }
    return false;
  }

  if ((now - last_sample_ms) < ACTIVE_CONTROL_PERIOD_MS)
  {
    return rl_bench_imu_confirmed;
  }

  last_sample_ms = now;
  if (!MPU6050_ReadSample(&sample) || !sample.valid)
  {
    imu_ready = false;
    last_retry_ms = now;
    App_RlBenchResetForImu(now);
    app_state = APP_STATE_FAULT;
    DebugLog_Printf(
        "[RL BENCH] MPU read lost faults=0x%08lX; all motors OFF\r\n",
        (unsigned long)Fault_GetFlags());
    return false;
  }

  if ((now - last_monitor_ms) >= MPU6050_MONITOR_PERIOD_MS)
  {
    last_monitor_ms = now;
    App_PrintImu(&sample);
  }

  if (!rl_bench_imu_confirmed)
  {
    App_RlBenchResetForImu(now);
    rl_bench_imu_confirmed = true;
    app_state = APP_STATE_DISARMED;
    DebugLog_Write(
        "[RL BENCH] valid MPU sample confirmed; 10-second motor delay begins\r\n");
  }
  return true;
}

static bool App_GetFreshCommand(uint32_t now, UnoControlCommand *command)
{
  if (!UNO_UART_GetControlCommand(command) || !command->valid)
  {
    return false;
  }

  /*
   * The UART IRQ can publish a newer command after App_Task captured `now`.
   * Sample the clock after copying the command so unsigned age arithmetic
   * cannot underflow and turn a fresh frame into a multi-day-old frame.
   */
  now = HAL_GetTick();
  return (now - command->received_tick_ms) <= ACTIVE_COMMAND_TIMEOUT_MS;
}

static bool App_EnableActive(const UnoControlCommand *command)
{
  if ((command == NULL) || !command->active_enabled ||
      !command->seat_imu_valid || !imu_ready || !actuators_ready ||
      Fault_HasCritical())
  {
    return false;
  }
  if (!Control_SetMode(CONTROL_MODE_IMU_DAMPING))
  {
    Fault_Set(FAULT_MOTOR_INIT_FAILED);
    App_SetDisarmed();
    return false;
  }

  Control_OnArm();
  active_enabled = true;
  app_state = APP_STATE_ARMED;
  DebugLog_Printf("[ACTIVE] ON command_seq=%lu; idle outputs coast, PWM on demand\r\n",
                  (unsigned long)command->sequence);
  return true;
}

static void App_ActiveSafetyTask(uint32_t now)
{
  UnoControlCommand command;
  bool command_fresh = App_GetFreshCommand(now, &command);

  if (!command_fresh)
  {
    if (active_enabled)
    {
      Fault_Set(FAULT_COMMAND_TIMEOUT);
      DebugLog_Write("[ACTIVE] command timeout; emergency disable\r\n");
      App_SetDisarmed();
    }
    return;
  }

  if (!command.active_enabled)
  {
    Fault_Clear(FAULT_COMMAND_TIMEOUT);
    if (active_enabled) { App_SetDisarmed(); }
    else if (!Fault_HasCritical()) { app_state = APP_STATE_DISARMED; }
    return;
  }

  if (!command.seat_imu_valid || !imu_ready || !actuators_ready ||
      Fault_HasCritical())
  {
    if (active_enabled) { App_SetDisarmed(); }
    return;
  }

  if (!active_enabled)
  {
    (void)App_EnableActive(&command);
  }
}

static bool App_UpdateActiveControl(const Mpu6050Sample *chassis_sample,
                                    uint32_t now)
{
  UnoControlCommand command;
  ControlImuInput chassis;
  ControlImuInput seat;
  float chassis_accel_raw[3];
  float chassis_gyro_raw[3];

  if (!active_enabled) { return true; }
  if (!App_GetFreshCommand(now, &command) || !command.active_enabled ||
      !command.seat_imu_valid || (chassis_sample == NULL) ||
      !chassis_sample->valid)
  {
    return false;
  }

  /* Software-I2C stamps the chassis sample after App_Task captured `now`. */
  now = HAL_GetTick();

  chassis_accel_raw[0] =
      (float)chassis_sample->accel_mg[0] * STANDARD_GRAVITY_MPS2_PER_MG;
  chassis_accel_raw[1] =
      (float)chassis_sample->accel_mg[1] * STANDARD_GRAVITY_MPS2_PER_MG;
  chassis_accel_raw[2] =
      (float)chassis_sample->accel_mg[2] * STANDARD_GRAVITY_MPS2_PER_MG;
  chassis_gyro_raw[0] =
      (float)chassis_sample->gyro_mdps[0] * RADIANS_PER_SECOND_PER_MDPS;
  chassis_gyro_raw[1] =
      (float)chassis_sample->gyro_mdps[1] * RADIANS_PER_SECOND_PER_MDPS;
  chassis_gyro_raw[2] =
      (float)chassis_sample->gyro_mdps[2] * RADIANS_PER_SECOND_PER_MDPS;

  chassis.accel_mps2[0] = (float)CHASSIS_IMU_ACCEL_SIGN_X *
      chassis_accel_raw[CHASSIS_IMU_ACCEL_MAP_X];
  chassis.accel_mps2[1] = (float)CHASSIS_IMU_ACCEL_SIGN_Y *
      chassis_accel_raw[CHASSIS_IMU_ACCEL_MAP_Y];
  chassis.accel_mps2[2] = (float)CHASSIS_IMU_ACCEL_SIGN_Z *
      chassis_accel_raw[CHASSIS_IMU_ACCEL_MAP_Z];
  chassis.gyro_rads[0] = (float)CHASSIS_IMU_GYRO_SIGN_X *
      chassis_gyro_raw[CHASSIS_IMU_GYRO_MAP_X];
  chassis.gyro_rads[1] = (float)CHASSIS_IMU_GYRO_SIGN_Y *
      chassis_gyro_raw[CHASSIS_IMU_GYRO_MAP_Y];
  chassis.gyro_rads[2] = (float)CHASSIS_IMU_GYRO_SIGN_Z *
      chassis_gyro_raw[CHASSIS_IMU_GYRO_MAP_Z];

  seat.accel_mps2[0] = (float)SEAT_IMU_ACCEL_SIGN_X *
      command.seat_accel_mps2[SEAT_IMU_ACCEL_MAP_X];
  seat.accel_mps2[1] = (float)SEAT_IMU_ACCEL_SIGN_Y *
      command.seat_accel_mps2[SEAT_IMU_ACCEL_MAP_Y];
  seat.accel_mps2[2] = (float)SEAT_IMU_ACCEL_SIGN_Z *
      command.seat_accel_mps2[SEAT_IMU_ACCEL_MAP_Z];
  seat.gyro_rads[0] = (float)SEAT_IMU_GYRO_SIGN_X *
      command.seat_gyro_rads[SEAT_IMU_GYRO_MAP_X];
  seat.gyro_rads[1] = (float)SEAT_IMU_GYRO_SIGN_Y *
      command.seat_gyro_rads[SEAT_IMU_GYRO_MAP_Y];
  seat.gyro_rads[2] = (float)SEAT_IMU_GYRO_SIGN_Z *
      command.seat_gyro_rads[SEAT_IMU_GYRO_MAP_Z];
  chassis.timestamp_ms = chassis_sample->timestamp_ms;
  chassis.valid = chassis_sample->valid &&
      ((now - chassis_sample->timestamp_ms) <= ACTIVE_IMU_TIMEOUT_MS);
  seat.timestamp_ms = command.received_tick_ms;
  seat.valid = command.seat_imu_valid &&
      ((now - command.received_tick_ms) <= ACTIVE_IMU_TIMEOUT_MS);

  return Control_UpdateActive(
      (float)ACTIVE_CONTROL_PERIOD_MS / 1000.0f,
      &chassis,
      &seat,
      true);
}

static void App_UpdateImuShadow(void)
{
  const Mpu6050Sample *sample = MPU6050_GetLatest();
  UnoControlCommand command = { 0 };
  ImuShadowInput chassis = { 0 }, seat = { 0 };
  uint32_t now, axis;
  if (IMU_PD_SHADOW_MODE == 0) { return; }
  (void)UNO_UART_GetControlCommand(&command);
  /* Refresh after I2C and the atomic UART copy: avoid future-tick underflow. */
  now = HAL_GetTick();
  if ((now - last_shadow_update_ms) < CONTROL_PERIOD_MS) { return; }
  last_shadow_update_ms = now;
  if (sample != NULL)
  {
    chassis.timestamp_ms = sample->timestamp_ms;
    chassis.sequence = sample->timestamp_ms;
    chassis.valid = imu_ready && sample->valid;
    for (axis = 0U; axis < 3U; ++axis)
    {
      chassis.accel_mps2[axis] = (float)sample->accel_mg[axis] * STANDARD_GRAVITY_MPS2_PER_MG;
      chassis.gyro_rads[axis] = (float)sample->gyro_mdps[axis] * RADIANS_PER_SECOND_PER_MDPS;
    }
  }
  seat.timestamp_ms = command.received_tick_ms;
  seat.sequence = command.sequence;
  seat.valid = command.valid && command.seat_imu_valid;
  for (axis = 0U; axis < 3U; ++axis)
  {
    seat.accel_mps2[axis] = command.seat_accel_mps2[axis];
    seat.gyro_rads[axis] = command.seat_gyro_rads[axis];
  }
  ImuShadow_Update(now, &chassis, &seat, MotorDriver_AreAllDisabled());
}

void App_Init(void)
{
  uint32_t index;

  app_state = APP_STATE_INIT;
  last_monitor_ms = 0U;
  last_sample_ms = 0U;
  last_retry_ms = HAL_GetTick();
  last_motor_update_ms = last_retry_ms;
  last_shadow_update_ms = last_retry_ms;
  last_control_interval_us = 0U;
  control_overrun_count = 0U;
  encoder_zero_confirmed = false;
  imu_ready = false;
  actuators_ready = false;
  active_enabled = false;
  rl_bench_state = RL_BENCH_WAIT_START;
  rl_bench_state_tick = last_retry_ms;
  rl_bench_coast_applied = true;
  rl_bench_imu_confirmed = false;
  motor_sequence_state = MOTOR_SEQUENCE_WAIT_START;
  motor_sequence_state_tick = last_retry_ms;
  motor_sequence_step_index = 0U;
  motor_sequence_imu_confirmed = false;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    motor_sequence_encoder_start[index] = 0LL;
    motor_sequence_quiet_start[index] = 0LL;
  }

  Fault_Init();
  DebugLog_Init();
  if (!DebugCLI_Init())
  {
    DebugLog_Write("[DEBUG] USART3 RX CLI initialization failed\r\n");
  }
  if (COMMISSIONING_MODE != 0)
  {
    ImuShadow_Init();
    Commissioning_Init();
  }
  else if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    DebugLog_Write(
        "\r\n=== ONE-SHOT FOUR-MOTOR CONNECTION TEST ===\r\n");
    DebugLog_Write(
        "[MOTOR SEQUENCE] FL -> FR -> RL -> RR -> FL+RR -> FR+RL\r\n");
    DebugLog_Write(
        "[MOTOR SEQUENCE] individual +30%, diagonal return -30%, 250ms each\r\n");
  }
  else if (RL_BENCH_TEST_MODE != 0)
  {
    DebugLog_Write(
        "\r\n=== TEMPORARY RL-ONLY 50% TIMED REVERSAL TEST ===\r\n");
  }
  else
  {
    DebugLog_Write(
        "\r\n=== WEB-COMMANDED DUAL-IMU ACTIVE SUSPENSION ===\r\n");
    DebugLog_Write(
        "[ACTIVE DEMO] center FL/FR bell cranks before reset; RL/RR stay OFF\r\n");
  }
  if (!UNO_UART_Init())
  {
    DebugLog_Write("[UNO] USART2 full-duplex initialization failed\r\n");
  }
  else
  {
    DebugLog_Write(
        "[UNO] USART2 ready: PA2 TX, PA3 RX, 115200 baud\r\n");
  }
  /* Passive encoder diagnostics remain available even if the MPU is absent. */
  if (COMMISSIONING_MODE != 0) { actuators_ready = App_InitializeActuators(); }
  /* Motor motion still requires current valid IMU samples. */
  if (App_TryInitializeImu())
  {
    if (!actuators_ready) { actuators_ready = App_InitializeActuators(); }
    MotorDriver_DisableAll();
  }
  else
  {
    if (COMMISSIONING_MODE == 0) { actuators_ready = false; }
    if (MOTOR_SEQUENCE_TEST_MODE != 0)
    {
      DebugLog_Write(
          "[MOTOR SEQUENCE] actuator initialization deferred until MPU6050 is valid\r\n");
    }
    else if (COMMISSIONING_MODE != 0)
    {
      DebugLog_Write("[DIAG] MPU invalid; passive capture/probe only, motor tests blocked\r\n");
    }
    else
    {
      DebugLog_Write(
          "[ACTIVE DEMO] actuator initialization deferred until MPU6050 is valid\r\n");
    }
  }
  if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    motor_sequence_state_tick = HAL_GetTick();
    DebugLog_Write(
        "[MOTOR SEQUENCE] all motors OFF until a valid MPU sample is received\r\n");
    DebugLog_Write(
        "[MOTOR SEQUENCE] one-shot only; maximum two simultaneous motors\r\n");
  }
  else if (RL_BENCH_TEST_MODE != 0)
  {
    rl_bench_state_tick = HAL_GetTick();
    DebugLog_Write(
        "[RL BENCH] all motors OFF until a valid MPU sample is received\r\n");
    DebugLog_Write(
        "[RL BENCH] 50% for 250ms, stop 750ms, reverse, repeat\r\n");
  }

  /*
   * App initialization can legitimately take more than 100 ms (MPU probing,
   * UART banners, and actuator setup).  Start the encoder timing window after
   * initialization so the first normal update is not rejected as a stale dt.
   */
  last_motor_update_ms = HAL_GetTick();
}

void App_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t motor_elapsed_ms;

  DebugCLI_Task();
  UNO_UART_Task();
  if ((COMMISSIONING_MODE == 0) && (RL_BENCH_TEST_MODE == 0) &&
      (MOTOR_SEQUENCE_TEST_MODE == 0))
  {
    App_ActiveSafetyTask(now);
  }

  /* UART and software-I2C work can add jitter; use real elapsed time for CPS. */
  now = HAL_GetTick();
  motor_elapsed_ms = now - last_motor_update_ms;
  if (motor_elapsed_ms >= CONTROL_PERIOD_MS)
  {
    last_motor_update_ms = now;
    last_control_interval_us = motor_elapsed_ms > (UINT32_MAX / 1000U) ?
        UINT32_MAX : motor_elapsed_ms * 1000U;
    if (motor_elapsed_ms > COMMISSIONING_MAX_LOOP_GAP_MS) { ++control_overrun_count; }
    Encoder_UpdateAll((float)motor_elapsed_ms / 1000.0f);
    MotorDriver_Update();
  }

  if (COMMISSIONING_MODE != 0)
  {
    if (!imu_ready)
    {
      if ((now - last_retry_ms) >= MPU6050_RETRY_PERIOD_MS)
      {
        last_retry_ms = now;
        if (BODY_WEB_AUTO_CALIBRATE != 0 && g_imu_shadow.state == IMU_SHADOW_UNCALIBRATED &&
            g_imu_shadow.calibration_id == 0U && !Commissioning_IsBusy()) {
          MotorDriver_DisableAll(); /* Initial warm-up must not consume the OFF calibration. */
        } else { Commissioning_Stop(); } /* Never restart a failed/running controller. */
        (void)App_TryInitializeImu();
        Encoder_SynchronizeRawCounts();
        last_motor_update_ms = HAL_GetTick();
        last_control_interval_us = 0U;
        DebugLog_Write("#DIAG,capture_gap=MPU_reinitialization,encoder_raw_resynchronized\r\n");
      }
    }
    else if ((now - last_sample_ms) >= MPU6050_SAMPLE_PERIOD_MS)
    {
      Mpu6050Sample sample;
      last_sample_ms = now;
      if (!MPU6050_ReadSample(&sample) || !sample.valid)
      {
        imu_ready = false;
        last_retry_ms = HAL_GetTick();
        Fault_Set(FAULT_IMU_IO_ERROR);
      }
    }
    /* Align counts with the capture timestamp after software-I2C work. */
    now = HAL_GetTick();
    motor_elapsed_ms = now - last_motor_update_ms;
    if (motor_elapsed_ms >= CONTROL_PERIOD_MS)
    {
      last_motor_update_ms = now;
      last_control_interval_us = motor_elapsed_ms > (UINT32_MAX / 1000U) ?
          UINT32_MAX : motor_elapsed_ms * 1000U;
      if (motor_elapsed_ms > COMMISSIONING_MAX_LOOP_GAP_MS) { ++control_overrun_count; }
      Encoder_UpdateAll((float)motor_elapsed_ms / 1000.0f);
      MotorDriver_Update();
    }
    App_UpdateImuShadow();
    Commissioning_Task(actuators_ready, imu_ready);
    app_state = Commissioning_HasBlockingFaults() ? APP_STATE_FAULT :
        (Commissioning_IsDriving() ? APP_STATE_ARMED : APP_STATE_DISARMED);
    return;
  }

  if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    bool imu_sample_ok;

    /*
     * Keep refreshing chassis-IMU telemetry even after this one-shot test has
     * completed or latched a fault.  Output state is still checked below and
     * all motors remain disabled in either terminal state.
     */
    imu_sample_ok = App_MotorSequenceImuGate(now);
    if (Fault_HasCritical() ||
        (motor_sequence_state == MOTOR_SEQUENCE_FAULT))
    {
      MotorDriver_DisableAll();
      motor_sequence_state = MOTOR_SEQUENCE_FAULT;
      app_state = APP_STATE_FAULT;
      return;
    }
    if (!imu_sample_ok)
    {
      return;
    }
    if (motor_sequence_state == MOTOR_SEQUENCE_COMPLETE)
    {
      MotorDriver_DisableAll();
      app_state = APP_STATE_DISARMED;
      return;
    }
    if (motor_sequence_state == MOTOR_SEQUENCE_FAULT)
    {
      MotorDriver_DisableAll();
      app_state = APP_STATE_FAULT;
      return;
    }
    App_MotorSequenceTask(now);
    return;
  }

  if (RL_BENCH_TEST_MODE != 0)
  {
    if (!App_RlBenchImuGate(now))
    {
      return;
    }
    App_RlBenchTask(now);
    return;
  }

  if (!imu_ready)
  {
    if ((now - last_retry_ms) >= MPU6050_RETRY_PERIOD_MS)
    {
      last_retry_ms = now;
      if (App_TryInitializeImu() && !actuators_ready)
      {
        actuators_ready = App_InitializeActuators();
        MotorDriver_DisableAll();
      }
    }
    return;
  }

  if ((now - last_sample_ms) >= ACTIVE_CONTROL_PERIOD_MS)
  {
    Mpu6050Sample sample;
    last_sample_ms = now;

    if (MPU6050_ReadSample(&sample))
    {
      if ((now - last_monitor_ms) >= MPU6050_MONITOR_PERIOD_MS)
      {
        last_monitor_ms = now;
        App_PrintImu(&sample);
      }
      if (!App_UpdateActiveControl(&sample, HAL_GetTick()))
      {
        Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
        DebugLog_Write("[ACTIVE] invalid/stale IMU input; emergency disable\r\n");
        App_SetDisarmed();
      }
    }
    else
    {
      imu_ready = false;
      last_retry_ms = now;
      DebugLog_Printf("[MPU6050] READ FAIL faults=0x%08lX; retrying\r\n",
                      (unsigned long)Fault_GetFlags());
      App_SetDisarmed();
    }
  }
}

void App_RunOnce(void) { App_Task(); }
void App_OnControlTimerElapsed(void) { }
AppState App_GetState(void) { return app_state; }

bool App_Arm(void)
{
  /* Only a fresh authenticated web command may arm active suspension. */
  return false;
}

void App_Disarm(void) { App_SetDisarmed(); }

void App_EmergencyStop(void)
{
  if (COMMISSIONING_MODE != 0) { Commissioning_Stop(); }
  MotorDriver_DisableAll();
  active_enabled = false;
  Fault_Set(FAULT_EMERGENCY_STOP);
  rl_bench_state = RL_BENCH_FAULT;
  motor_sequence_state = MOTOR_SEQUENCE_FAULT;
  app_state = APP_STATE_FAULT;
}

bool App_ClearFault(void)
{
  UnoControlCommand command;
  if ((COMMISSIONING_MODE != 0) && Commissioning_IsBusy()) { return false; }
  if ((BODY_WEB_PD_MODE != 0 || ((COMMISSIONING_MODE == 0) && (RL_BENCH_TEST_MODE == 0) &&
      (MOTOR_SEQUENCE_TEST_MODE == 0))) &&
      UNO_UART_GetControlCommand(&command) && command.active_enabled)
  {
    return false;
  }
  Fault_ClearAll();
  Control_Reset();
  MotorDriver_DisableAll();
  active_enabled = false;
  app_state = APP_STATE_DISARMED;
  if (MOTOR_SEQUENCE_TEST_MODE != 0)
  {
    App_MotorSequenceResetForImu(HAL_GetTick());
    DebugLog_Write(
        "[MOTOR SEQUENCE] faults cleared; 5-second delay will restart after valid MPU\r\n");
  }
  else if (RL_BENCH_TEST_MODE != 0)
  {
    rl_bench_state = RL_BENCH_WAIT_START;
    rl_bench_state_tick = HAL_GetTick();
    rl_bench_coast_applied = true;
    rl_bench_imu_confirmed = false;
    encoder_zero_confirmed = false;
    DebugLog_Write(
        "[RL BENCH] faults cleared; restart delay reset to 10 seconds\r\n");
  }
  return true;
}

void App_ConfirmEncoderZero(void)
{
  Encoder_ZeroAll();
  encoder_zero_confirmed = true;
}

bool App_IsEncoderZeroConfirmed(void) { return encoder_zero_confirmed; }
uint32_t App_GetControlOverrunCount(void) { return control_overrun_count; }
uint32_t App_GetLastControlIntervalUs(void) { return last_control_interval_us; }

#endif /* MOTOR_STANDALONE_CYCLE_MODE */
