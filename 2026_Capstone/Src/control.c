#include "control.h"

#include "app_config.h"
#include "encoder.h"
#include "fault.h"
#include "main.h"
#include "motor.h"
#include "pid.h"

#include <math.h>

static ControlMode control_mode;
static float manual_duty[MOTOR_COUNT];
static int64_t position_target[MOTOR_COUNT];
static PIDController position_pid[MOTOR_COUNT];
static uint32_t last_command_tick;
static float active_component[3];
static float active_output[MOTOR_COUNT];
static float previous_heave_error;
static float filtered_heave_derivative;
static bool heave_derivative_ready;
static uint8_t active_pair;
static uint32_t last_pair_switch_tick;
static float demo_angle_deg[MOTOR_COUNT];
static float active_reference[5];
static uint32_t active_reference_samples;
static uint32_t active_arm_tick;
static bool active_reference_ready;

static const float pid_kp[MOTOR_COUNT] =
{
  MOTOR_FL_PID_KP, MOTOR_FR_PID_KP, MOTOR_RL_PID_KP, MOTOR_RR_PID_KP
};
static const float pid_ki[MOTOR_COUNT] =
{
  MOTOR_FL_PID_KI, MOTOR_FR_PID_KI, MOTOR_RL_PID_KI, MOTOR_RR_PID_KI
};
static const float pid_kd[MOTOR_COUNT] =
{
  MOTOR_FL_PID_KD, MOTOR_FR_PID_KD, MOTOR_RL_PID_KD, MOTOR_RR_PID_KD
};

static bool Control_IsValidMotor(MotorId id)
{
  return ((uint32_t)id < (uint32_t)MOTOR_COUNT);
}

static bool Control_IsMotorInActivePair(uint32_t motor, uint8_t pair)
{
  if (pair == 0U)
  {
    return (motor == (uint32_t)MOTOR_FL) ||
           (motor == (uint32_t)MOTOR_RR);
  }
  return (motor == (uint32_t)MOTOR_FR) ||
         (motor == (uint32_t)MOTOR_RL);
}

static void Control_StopOutputs(void)
{
  MotorDriver_StopAll();
}

static bool Control_CheckPositionLimits(void)
{
  uint32_t index;

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorConfig *config = MotorDriver_GetConfig((MotorId)index);
    int64_t position = Encoder_GetRelativeCount((MotorId)index);

    if ((config != NULL) && config->limits_enabled &&
        ((position < config->position_min_count) ||
         (position > config->position_max_count)))
    {
      Fault_Set(FAULT_POSITION_LIMIT);
      Control_StopOutputs();
      return false;
    }
  }
  return true;
}

void Control_Init(void)
{
  uint32_t index;

  control_mode = CONTROL_MODE_MANUAL;
  last_command_tick = HAL_GetTick();
  active_component[0] = 0.0f;
  active_component[1] = 0.0f;
  active_component[2] = 0.0f;
  previous_heave_error = 0.0f;
  filtered_heave_derivative = 0.0f;
  heave_derivative_ready = false;
  active_pair = 0U;
  last_pair_switch_tick = HAL_GetTick();
  active_arm_tick = HAL_GetTick();
  active_reference_samples = 0U;
  active_reference_ready = false;
  for (index = 0U; index < 5U; ++index)
  {
    active_reference[index] = 0.0f;
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    manual_duty[index] = 0.0f;
    position_target[index] = 0LL;
    PID_Init(&position_pid[index],
             pid_kp[index], pid_ki[index], pid_kd[index],
             -MOTOR_TEST_MAX_DUTY, MOTOR_TEST_MAX_DUTY,
             -MOTOR_PID_INTEGRATOR_LIMIT, MOTOR_PID_INTEGRATOR_LIMIT);
    active_output[index] = 0.0f;
    demo_angle_deg[index] = 0.0f;
  }
}

void Control_Reset(void)
{
  uint32_t index;

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    manual_duty[index] = 0.0f;
    position_target[index] = Encoder_GetRelativeCount((MotorId)index);
    PID_Reset(&position_pid[index]);
    active_output[index] = 0.0f;
  }
  active_component[0] = 0.0f;
  active_component[1] = 0.0f;
  active_component[2] = 0.0f;
  previous_heave_error = 0.0f;
  filtered_heave_derivative = 0.0f;
  heave_derivative_ready = false;
  active_pair = 0U;
  last_pair_switch_tick = HAL_GetTick();
  active_arm_tick = HAL_GetTick();
  active_reference_samples = 0U;
  active_reference_ready = false;
  for (index = 0U; index < 5U; ++index)
  {
    active_reference[index] = 0.0f;
  }
  last_command_tick = HAL_GetTick();
  Control_StopOutputs();
}

bool Control_SetMode(ControlMode mode)
{
  if ((mode != CONTROL_MODE_MANUAL) &&
      (mode != CONTROL_MODE_POSITION) &&
      (mode != CONTROL_MODE_IMU_DAMPING))
  {
    Fault_Set(FAULT_INTERNAL_STATE);
    return false;
  }
  control_mode = mode;
  Control_Reset();
  return true;
}

ControlMode Control_GetMode(void)
{
  return control_mode;
}

bool Control_SetManualDuty(MotorId id, float duty)
{
  if (!Control_IsValidMotor(id) || !isfinite(duty))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }
  if (duty > MOTOR_TEST_MAX_DUTY)
  {
    duty = MOTOR_TEST_MAX_DUTY;
  }
  else if (duty < -MOTOR_TEST_MAX_DUTY)
  {
    duty = -MOTOR_TEST_MAX_DUTY;
  }
  manual_duty[id] = duty;
  last_command_tick = HAL_GetTick();
  return true;
}

float Control_GetManualDuty(MotorId id)
{
  return Control_IsValidMotor(id) ? manual_duty[id] : 0.0f;
}

bool Control_SetPositionTarget(MotorId id, int64_t target_count)
{
  const MotorConfig *config;

  if (!Control_IsValidMotor(id))
  {
    Fault_Set(FAULT_INVALID_MOTOR_COMMAND);
    return false;
  }
  config = MotorDriver_GetConfig(id);
  if ((config != NULL) && config->limits_enabled)
  {
    if (target_count < config->position_min_count)
    {
      target_count = config->position_min_count;
    }
    else if (target_count > config->position_max_count)
    {
      target_count = config->position_max_count;
    }
  }
  position_target[id] = target_count;
  last_command_tick = HAL_GetTick();
  return true;
}

int64_t Control_GetPositionTarget(MotorId id)
{
  return Control_IsValidMotor(id) ? position_target[id] : 0LL;
}

void Control_OnArm(void)
{
  last_command_tick = HAL_GetTick();
  active_arm_tick = last_command_tick;
  active_reference_samples = 0U;
  active_reference_ready = false;
}

void Control_OnDisarm(void)
{
  Control_Reset();
}

bool Control_Update(float dt_s, const ImuSample *imu_sample, bool armed)
{
  float output[MOTOR_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };
  uint32_t index;

  if (!isfinite(dt_s) || (dt_s <= 0.0f) || (dt_s > 0.1f))
  {
    Fault_Set(FAULT_INVALID_CONTROL_DT);
    Control_StopOutputs();
    return false;
  }
  if (!armed)
  {
    Control_StopOutputs();
    return true;
  }
  if (!Control_CheckPositionLimits())
  {
    return false;
  }

  if (control_mode == CONTROL_MODE_MANUAL)
  {
    if ((HAL_GetTick() - last_command_tick) > MOTOR_COMMAND_TIMEOUT_MS)
    {
      Fault_Set(FAULT_COMMAND_TIMEOUT);
      Control_StopOutputs();
      return false;
    }
    for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
    {
      output[index] = manual_duty[index];
    }
  }
  else if (control_mode == CONTROL_MODE_POSITION)
  {
    for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
    {
      float error = (float)(position_target[index] -
                            Encoder_GetRelativeCount((MotorId)index));
      if (!PID_Update(&position_pid[index], error, dt_s, &output[index]))
      {
        Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
        Control_StopOutputs();
        return false;
      }
    }
  }
  else if (control_mode == CONTROL_MODE_IMU_DAMPING)
  {
    float heave;
    float roll;
    float pitch;

    if ((imu_sample == NULL) || !imu_sample->valid ||
        ((HAL_GetTick() - imu_sample->timestamp_ms) > IMU_DATA_TIMEOUT_MS))
    {
      Fault_Set(FAULT_IMU_SPI_ERROR);
      Control_StopOutputs();
      return false;
    }
    heave = -imu_sample->accel_mps2[2] * IMU_DAMPING_HEAVE_GAIN;
    roll = -imu_sample->gyro_rads[0] * IMU_DAMPING_ROLL_GAIN;
    pitch = -imu_sample->gyro_rads[1] * IMU_DAMPING_PITCH_GAIN;
    output[MOTOR_FL] = heave - roll + pitch;
    output[MOTOR_FR] = heave + roll + pitch;
    output[MOTOR_RL] = heave - roll - pitch;
    output[MOTOR_RR] = heave + roll - pitch;
  }
  else
  {
    Fault_Set(FAULT_INTERNAL_STATE);
    Control_StopOutputs();
    return false;
  }

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if (!isfinite(output[index]) ||
        !MotorDriver_SetDuty((MotorId)index, output[index]))
    {
      Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
      Control_StopOutputs();
      return false;
    }
  }
  return true;
}

uint32_t Control_GetLastCommandTick(void)
{
  return last_command_tick;
}

static float Control_Clamp(float value, float limit)
{
  if (value > limit) { return limit; }
  if (value < -limit) { return -limit; }
  return value;
}

static void Control_UpdateDemoAngleEstimate(float dt_s)
{
  uint32_t index;

  if (ACTIVE_DEMO_ANGLE_LIMIT_ENABLED == 0) { return; }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorState *state = MotorDriver_GetState((MotorId)index);
    const MotorConfig *config = MotorDriver_GetConfig((MotorId)index);
    float applied = ((state != NULL) && state->enabled) ?
        state->applied_command : 0.0f;
    float logical_applied = (config != NULL) ?
        applied * (float)config->pwm_sign : applied;

    demo_angle_deg[index] +=
        logical_applied * ACTIVE_DEMO_SPEED_DPS_AT_FULL_DUTY * dt_s;
    demo_angle_deg[index] = Control_Clamp(
        demo_angle_deg[index], ACTIVE_DEMO_MAX_ABS_ANGLE_DEG);
  }
}

static float Control_ApplyDemoAngleLimit(uint32_t motor, float command)
{
  if ((ACTIVE_DEMO_ANGLE_LIMIT_ENABLED == 0) ||
      (motor >= (uint32_t)MOTOR_COUNT))
  {
    return command;
  }
  if (((demo_angle_deg[motor] >= ACTIVE_DEMO_MAX_ABS_ANGLE_DEG) &&
       (command > 0.0f)) ||
      ((demo_angle_deg[motor] <= -ACTIVE_DEMO_MAX_ABS_ANGLE_DEG) &&
       (command < 0.0f)))
  {
    return 0.0f;
  }
  return command;
}

bool Control_UpdateActive(float dt_s,
                          const ControlImuInput *chassis,
                          const ControlImuInput *seat,
                          bool armed)
{
  float target_component[3];
  float requested[MOTOR_COUNT];
  float alpha;
  float derivative_alpha;
  float heave_error;
  float heave_derivative;
  float chassis_roll;
  float chassis_pitch;
  float seat_roll;
  float seat_pitch;
  float roll_error;
  float pitch_error;
  float roll_rate_error;
  float pitch_rate_error;
  float reference_input[5];
  float max_delta;
  bool pair_demand[2] = { false, false };
  bool selected[MOTOR_COUNT] = { false, false, false, false };
  uint32_t now;
  uint32_t axis;
  uint32_t index;

  if (!isfinite(dt_s) || (dt_s <= 0.0f) || (dt_s > 0.1f))
  {
    Control_StopOutputs();
    return false;
  }
  Control_UpdateDemoAngleEstimate(dt_s);
  if (!armed)
  {
    Control_StopOutputs();
    return true;
  }
  if ((chassis == NULL) || (seat == NULL) ||
      !chassis->valid || !seat->valid)
  {
    Control_StopOutputs();
    return false;
  }
  for (axis = 0U; axis < 3U; ++axis)
  {
    if (!isfinite(chassis->accel_mps2[axis]) ||
        !isfinite(chassis->gyro_rads[axis]) ||
        !isfinite(seat->accel_mps2[axis]) ||
        !isfinite(seat->gyro_rads[axis]))
    {
      Control_StopOutputs();
      return false;
    }
  }
  if (!Control_CheckPositionLimits()) { return false; }

  /*
   * PD control without an integral term:
   * - heave P: relative vertical acceleration
   * - heave D: filtered derivative of relative vertical acceleration
   * - roll/pitch P: relative gravity-referenced angle
   * - roll/pitch D: relative angular rate
  */
  heave_error = seat->accel_mps2[2] - chassis->accel_mps2[2];
  /*
   * Inputs are +X forward, +Y right, +Z down, while an accelerometer at rest
   * reports specific force toward -Z. Negating Y/Z gives the gravity vector
   * used for roll, avoiding the false +/-180 degree level attitude.
   */
  chassis_roll = atan2f(-chassis->accel_mps2[1],
                        -chassis->accel_mps2[2]);
  seat_roll = atan2f(-seat->accel_mps2[1], -seat->accel_mps2[2]);
  chassis_pitch = atan2f(
      chassis->accel_mps2[0],
      sqrtf(chassis->accel_mps2[1] * chassis->accel_mps2[1] +
            chassis->accel_mps2[2] * chassis->accel_mps2[2]));
  seat_pitch = atan2f(
      seat->accel_mps2[0],
      sqrtf(seat->accel_mps2[1] * seat->accel_mps2[1] +
            seat->accel_mps2[2] * seat->accel_mps2[2]));
  roll_error = seat_roll - chassis_roll;
  pitch_error = seat_pitch - chassis_pitch;
  roll_rate_error = seat->gyro_rads[0] - chassis->gyro_rads[0];
  pitch_rate_error = seat->gyro_rads[1] - chassis->gyro_rads[1];

  /*
   * Keep every driver disabled for the first second after ACTIVE ON while
   * learning the installed sensor offsets. Control then reacts to motion
   * relative to that pose instead of jumping toward an assumed perfect zero.
   */
  reference_input[0] = heave_error;
  reference_input[1] = roll_error;
  reference_input[2] = pitch_error;
  reference_input[3] = roll_rate_error;
  reference_input[4] = pitch_rate_error;
  if (!active_reference_ready)
  {
    ++active_reference_samples;
    for (axis = 0U; axis < 5U; ++axis)
    {
      active_reference[axis] +=
          (reference_input[axis] - active_reference[axis]) /
          (float)active_reference_samples;
    }
    Control_StopOutputs();
    if ((HAL_GetTick() - active_arm_tick) < ACTIVE_ARM_SETTLE_MS)
    {
      return true;
    }
    active_reference_ready = true;
    heave_derivative_ready = false;
  }

  heave_error -= active_reference[0];
  roll_error -= active_reference[1];
  pitch_error -= active_reference[2];
  roll_rate_error -= active_reference[3];
  pitch_rate_error -= active_reference[4];
  if (!heave_derivative_ready)
  {
    previous_heave_error = heave_error;
    filtered_heave_derivative = 0.0f;
    heave_derivative_ready = true;
  }
  heave_derivative = (heave_error - previous_heave_error) / dt_s;
  previous_heave_error = heave_error;
  derivative_alpha = dt_s / (ACTIVE_DERIVATIVE_TAU_S + dt_s);
  filtered_heave_derivative += derivative_alpha *
      (heave_derivative - filtered_heave_derivative);

  target_component[0] = -(ACTIVE_HEAVE_KP * heave_error +
                          ACTIVE_HEAVE_KD * filtered_heave_derivative);
  target_component[1] = -(ACTIVE_ROLL_KP * roll_error +
                          ACTIVE_ROLL_KD * roll_rate_error);
  target_component[2] = -(ACTIVE_PITCH_KP * pitch_error +
                          ACTIVE_PITCH_KD * pitch_rate_error);

  alpha = dt_s / (ACTIVE_FILTER_TAU_S + dt_s);
  for (axis = 0U; axis < 3U; ++axis)
  {
    active_component[axis] +=
        alpha * (target_component[axis] - active_component[axis]);
  }

  requested[MOTOR_FL] = active_component[0] - active_component[1] + active_component[2];
  requested[MOTOR_FR] = active_component[0] + active_component[1] + active_component[2];
  requested[MOTOR_RL] = active_component[0] - active_component[1] - active_component[2];
  requested[MOTOR_RR] = active_component[0] + active_component[1] - active_component[2];
  max_delta = ACTIVE_OUTPUT_SLEW_PER_S * dt_s;

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    float delta;

    requested[index] = Control_Clamp(requested[index], ACTIVE_MAX_DUTY);
    if (fabsf(requested[index]) < ACTIVE_OUTPUT_DEADBAND)
    {
      requested[index] = 0.0f;
    }
    delta = requested[index] - active_output[index];
    delta = Control_Clamp(delta, max_delta);
    active_output[index] += delta;
    active_output[index] =
        Control_ApplyDemoAngleLimit(index, active_output[index]);

    if ((fabsf(active_output[index]) >= ACTIVE_DRIVE_ENABLE_DUTY) ||
        (MotorDriver_IsEnabled((MotorId)index) &&
         (fabsf(active_output[index]) > ACTIVE_COAST_ENTER_DUTY)))
    {
      uint8_t pair = ((index == (uint32_t)MOTOR_FL) ||
                      (index == (uint32_t)MOTOR_RR)) ? 0U : 1U;
      pair_demand[pair] = true;
    }
  }

  /*
   * The bell-crank demo calculates all four corner commands but energizes
   * FL+FR only. The normal fallback retains diagonal-pair time slicing.
   */
  if (ACTIVE_DEMO_FRONT_ONLY != 0)
  {
    selected[MOTOR_FL] = true;
    selected[MOTOR_FR] = true;
  }
  else
  {
    now = HAL_GetTick();
    if (!pair_demand[active_pair] && pair_demand[active_pair ^ 1U])
    {
      active_pair ^= 1U;
      last_pair_switch_tick = now;
    }
    else if (pair_demand[0] && pair_demand[1] &&
             ((now - last_pair_switch_tick) >= ACTIVE_PAIR_SLICE_MS))
    {
      active_pair ^= 1U;
      last_pair_switch_tick = now;
    }
    for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
    {
      selected[index] = Control_IsMotorInActivePair(index, active_pair);
    }
  }

  /* Disable the old pair first so pair handover cannot transiently drive 3. */
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    if ((!selected[index] ||
         (fabsf(active_output[index]) <= ACTIVE_COAST_ENTER_DUTY)) &&
        MotorDriver_IsEnabled((MotorId)index))
    {
      MotorDriver_Disable((MotorId)index);
    }
  }

  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    float magnitude = fabsf(active_output[index]);
    bool motor_enabled = MotorDriver_IsEnabled((MotorId)index);

    /*
     * BTS7960 idle must be high-impedance for a compliant suspension.
     * EN stays low in the zero-output band (coast), and is asserted only
     * while this motor actually needs corrective PWM. Hysteresis prevents
     * EN chatter around zero.
     */
    if (!selected[index] || (magnitude <= ACTIVE_COAST_ENTER_DUTY))
    {
      continue;
    }
    if (!motor_enabled)
    {
      if (magnitude < ACTIVE_DRIVE_ENABLE_DUTY)
      {
        continue;
      }
      if (!MotorDriver_Enable((MotorId)index))
      {
        Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
        Control_StopOutputs();
        return false;
      }
    }
    if (!MotorDriver_SetDuty((MotorId)index, active_output[index]))
    {
      Fault_Set(FAULT_INVALID_CONTROL_OUTPUT);
      Control_StopOutputs();
      return false;
    }
  }
  last_command_tick = HAL_GetTick();
  return true;
}
