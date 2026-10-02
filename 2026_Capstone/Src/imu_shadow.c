#include "imu_shadow.h"
#include "app_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

volatile ImuShadowSnapshot g_imu_shadow;

typedef struct
{
  uint32_t sequence;
  uint32_t time_ms;
  uint32_t count;
  bool seen;
  bool pose_valid;
  bool accel_rejected;
  float mean[6];
  float m2[6];
  float q[4];
  float gyro[3];
  float rest_vertical;
} ShadowSensor;

static ShadowSensor sensors[2];
static float reference[3];
static float previous_heave;
static bool pd_seen;
static uint32_t calibration_failure;
static uint32_t calibration_mask;

_Static_assert(sizeof(g_imu_shadow) + sizeof(sensors) + sizeof(reference) +
    sizeof(previous_heave) + sizeof(pd_seen) + sizeof(calibration_failure) <= 1024U,
    "Recheck IMU shadow static RAM budget");

static float Shadow_Clamp(float x, float limit)
{
  return fmaxf(-limit, fminf(x, limit));
}

static float Shadow_Norm(const float v[3])
{
  return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

static float Shadow_Wrap(float angle)
{
  return atan2f(sinf(angle), cosf(angle));
}

static bool Shadow_Map(const ImuShadowInput *in, unsigned sensor,
                       float accel[3], float gyro[3])
{
  static const uint8_t amap[2][3] = {
    { CHASSIS_IMU_ACCEL_MAP_X, CHASSIS_IMU_ACCEL_MAP_Y, CHASSIS_IMU_ACCEL_MAP_Z },
    { SEAT_IMU_ACCEL_MAP_X, SEAT_IMU_ACCEL_MAP_Y, SEAT_IMU_ACCEL_MAP_Z }
  };
  static const int8_t asign[2][3] = {
    { CHASSIS_IMU_ACCEL_SIGN_X, CHASSIS_IMU_ACCEL_SIGN_Y, CHASSIS_IMU_ACCEL_SIGN_Z },
    { SEAT_IMU_ACCEL_SIGN_X, SEAT_IMU_ACCEL_SIGN_Y, SEAT_IMU_ACCEL_SIGN_Z }
  };
  static const uint8_t gmap[2][3] = {
    { CHASSIS_IMU_GYRO_MAP_X, CHASSIS_IMU_GYRO_MAP_Y, CHASSIS_IMU_GYRO_MAP_Z },
    { SEAT_IMU_GYRO_MAP_X, SEAT_IMU_GYRO_MAP_Y, SEAT_IMU_GYRO_MAP_Z }
  };
  static const int8_t gsign[2][3] = {
    { CHASSIS_IMU_GYRO_SIGN_X, CHASSIS_IMU_GYRO_SIGN_Y, CHASSIS_IMU_GYRO_SIGN_Z },
    { SEAT_IMU_GYRO_SIGN_X, SEAT_IMU_GYRO_SIGN_Y, SEAT_IMU_GYRO_SIGN_Z }
  };
  unsigned axis;
  for (axis = 0U; axis < 3U; ++axis)
  {
    accel[axis] = (float)asign[sensor][axis] * in->accel_mps2[amap[sensor][axis]];
    gyro[axis] = (float)gsign[sensor][axis] * in->gyro_rads[gmap[sensor][axis]];
    if (!isfinite(accel[axis]) || !isfinite(gyro[axis]) ||
        (fabsf(accel[axis]) > 100.0f) || (fabsf(gyro[axis]) > 20.0f)) { return false; }
  }
  return true;
}

static void Shadow_ClearPrediction(void)
{
  unsigned i;
  g_imu_shadow.flags &= ~(uint32_t)SHADOW_PREDICTION_VALID;
  g_imu_shadow.virtual_mask = 0U;
  for (i = 0U; i < 4U; ++i)
  {
    g_imu_shadow.requested_duty[i] = 0.0f;
    g_imu_shadow.selected_duty[i] = 0.0f;
  }
  for (i = 0U; i < 3U; ++i)
  {
    g_imu_shadow.error[i] = 0.0f;
    g_imu_shadow.rate[i] = 0.0f;
    g_imu_shadow.component[i] = 0.0f;
  }
  pd_seen = false;
}

void ImuShadow_Init(void)
{
  memset((void *)&g_imu_shadow, 0, sizeof(g_imu_shadow));
  memset(sensors, 0, sizeof(sensors));
  memset(reference, 0, sizeof(reference));
  calibration_failure = 0U;
  calibration_mask = 0U;
  pd_seen = false;
  previous_heave = 0.0f;
}

static bool Shadow_BeginCalibration(uint32_t now_ms, uint32_t required_mask)
{
  const uint32_t fresh = SHADOW_CHASSIS_FRESH | SHADOW_SEAT_FRESH;
  unsigned sensor;
  if ((IMU_PD_SHADOW_MODE == 0) ||
      (g_imu_shadow.state == IMU_SHADOW_CALIBRATING) ||
      ((g_imu_shadow.flags & required_mask) != required_mask) ||
      ((g_imu_shadow.flags & SHADOW_OUTPUT_NOT_OFF) != 0U))
  {
    return false;
  }
  Shadow_ClearPrediction();
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    sensors[sensor].count = 0U;
    sensors[sensor].pose_valid = false;
    memset(sensors[sensor].mean, 0, sizeof(sensors[sensor].mean));
    memset(sensors[sensor].m2, 0, sizeof(sensors[sensor].m2));
    g_imu_shadow.calibration_samples[sensor] = 0U;
    for (unsigned axis = 0U; axis < 3U; ++axis) {
      g_imu_shadow.gyro_bias_rads[sensor][axis] = 0.0f;
      g_imu_shadow.rest_accel_mps2[sensor][axis] = 0.0f;
    }
    sensors[sensor].rest_vertical = 0.0f;
  }
  calibration_failure = 0U;
  calibration_mask = required_mask;
  g_imu_shadow.calibrated_mask = 0U;
  g_imu_shadow.flags &= fresh;
  g_imu_shadow.calibration_start_ms = now_ms;
  g_imu_shadow.state = IMU_SHADOW_CALIBRATING;
  return true;
}

bool ImuShadow_BeginCalibration(uint32_t now_ms) { return Shadow_BeginCalibration(now_ms, 3U); }
bool ImuShadow_BeginBodyCalibration(uint32_t now_ms) { return Shadow_BeginCalibration(now_ms, 1U); }

void ImuShadow_CancelCalibration(void)
{
  if (g_imu_shadow.state == IMU_SHADOW_CALIBRATING)
  {
    g_imu_shadow.state = IMU_SHADOW_UNCALIBRATED;
    g_imu_shadow.flags &= ~(uint32_t)(SHADOW_CALIBRATED | SHADOW_PREDICTION_VALID);
    Shadow_ClearPrediction();
  }
}

static void Shadow_Collect(unsigned sensor, const float accel[3], const float gyro[3])
{
  ShadowSensor *s = &sensors[sensor];
  float norm = Shadow_Norm(accel);
  unsigned axis;
  if ((fabsf(norm / IMU_SHADOW_GRAVITY_MPS2 - 1.0f) >
       IMU_SHADOW_CAL_ACCEL_TOLERANCE) ||
      (Shadow_Norm(gyro) > IMU_SHADOW_CAL_MAX_GYRO_RADS))
  {
    calibration_failure |= SHADOW_CAL_MOTION;
  }
  ++s->count;
  for (axis = 0U; axis < 6U; ++axis)
  {
    float value = axis < 3U ? accel[axis] : gyro[axis - 3U];
    float delta = value - s->mean[axis];
    s->mean[axis] += delta / (float)s->count;
    s->m2[axis] += delta * (value - s->mean[axis]);
  }
  g_imu_shadow.calibration_samples[sensor] = s->count;
}

static void Shadow_Gravity(const float q[4], float down[3])
{
  down[0] = 2.0f * (q[1]*q[3] - q[0]*q[2]);
  down[1] = 2.0f * (q[2]*q[3] + q[0]*q[1]);
  down[2] = q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3];
}

static void Shadow_Anchor(ShadowSensor *s, const float accel[3])
{
  float roll = atan2f(-accel[1], -accel[2]);
  float pitch = atan2f(accel[0], sqrtf(accel[1]*accel[1] + accel[2]*accel[2]));
  float cr = cosf(0.5f*roll), sr = sinf(0.5f*roll);
  float cp = cosf(0.5f*pitch), sp = sinf(0.5f*pitch);
  s->q[0] = cr*cp;
  s->q[1] = sr*cp;
  s->q[2] = cr*sp;
  s->q[3] = -sr*sp;
  s->pose_valid = true;
}

static bool Shadow_Pose(unsigned sensor, const float accel[3], const float gyro[3],
                        uint32_t dt_ms)
{
  ShadowSensor *s = &sensors[sensor];
  float down[3], omega[3], next[4], norm, dot;
  float anorm = Shadow_Norm(accel);
  unsigned axis;
  if (anorm < 0.001f) { return false; }
  s->accel_rejected = false;
  if (!s->pose_valid || (dt_ms > ACTIVE_IMU_TIMEOUT_MS)) { Shadow_Anchor(s, accel); }
  else if (dt_ms > 0U)
  {
    float dt = (float)dt_ms * 0.001f;
    Shadow_Gravity(s->q, down);
    dot = -(accel[0]*down[0] + accel[1]*down[1] + accel[2]*down[2]) / anorm;
    for (axis = 0U; axis < 3U; ++axis)
    {
      omega[axis] = gyro[axis] - g_imu_shadow.gyro_bias_rads[sensor][axis];
    }
    if ((fabsf(anorm / IMU_SHADOW_GRAVITY_MPS2 - 1.0f) <=
         IMU_SHADOW_ACCEL_GATE_FRACTION) && (dot >= IMU_SHADOW_ACCEL_GATE_COS))
    {
      /* measured gravity cross estimated gravity, in common body axes. */
      for (axis = 0U; axis < 3U; ++axis)
      {
        unsigned j = (axis + 1U) % 3U, k = (axis + 2U) % 3U;
        omega[axis] += IMU_SHADOW_ATTITUDE_GAIN_PER_S *
            (-accel[j]*down[k] + accel[k]*down[j]) / anorm;
      }
    }
    else { s->accel_rejected = true; }
    next[0] = s->q[0] - 0.5f*dt*(s->q[1]*omega[0]+s->q[2]*omega[1]+s->q[3]*omega[2]);
    next[1] = s->q[1] + 0.5f*dt*(s->q[0]*omega[0]+s->q[2]*omega[2]-s->q[3]*omega[1]);
    next[2] = s->q[2] + 0.5f*dt*(s->q[0]*omega[1]+s->q[3]*omega[0]-s->q[1]*omega[2]);
    next[3] = s->q[3] + 0.5f*dt*(s->q[0]*omega[2]+s->q[1]*omega[1]-s->q[2]*omega[0]);
    norm = sqrtf(next[0]*next[0]+next[1]*next[1]+next[2]*next[2]+next[3]*next[3]);
    if (!isfinite(norm) || (norm < 0.001f)) { s->pose_valid = false; return false; }
    for (axis = 0U; axis < 4U; ++axis) { s->q[axis] = next[axis] / norm; }
  }
  Shadow_Gravity(s->q, down);
  for (axis = 0U; axis < 4U; ++axis) { g_imu_shadow.quaternion[sensor][axis] = s->q[axis]; }
  for (axis = 0U; axis < 3U; ++axis)
  {
    s->gyro[axis] = gyro[axis] - g_imu_shadow.gyro_bias_rads[sensor][axis];
    g_imu_shadow.angular_rate_rads[sensor][axis] = s->gyro[axis];
  }
  g_imu_shadow.roll_rad[sensor] = atan2f(down[1], down[2]);
  g_imu_shadow.pitch_rad[sensor] = atan2f(-down[0], sqrtf(down[1]*down[1]+down[2]*down[2]));
  g_imu_shadow.pose_time_ms[sensor] = s->time_ms;
  g_imu_shadow.vertical_linear_mps2[sensor] =
      accel[0]*down[0] + accel[1]*down[1] + accel[2]*down[2] +
      IMU_SHADOW_GRAVITY_MPS2 - s->rest_vertical;
  return isfinite(g_imu_shadow.vertical_linear_mps2[sensor]);
}

static void Shadow_FinishCalibration(void)
{
  unsigned sensor, axis;
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    ShadowSensor *s = &sensors[sensor];
    float avar = 0.0f, gvar = 0.0f;
    if ((calibration_mask & (1U << sensor)) == 0U) { continue; }
    uint32_t minimum = sensor == 0U ? IMU_SHADOW_MIN_CHASSIS_SAMPLES :
                                    IMU_SHADOW_MIN_SEAT_PACKETS;
    if (s->count < minimum) { calibration_failure |= SHADOW_CAL_SAMPLES; }
    if (s->count > 1U)
    {
      for (axis = 0U; axis < 3U; ++axis)
      {
        avar += s->m2[axis] / (float)(s->count - 1U);
        gvar += s->m2[axis+3U] / (float)(s->count - 1U);
      }
    }
    g_imu_shadow.accel_std_mps2[sensor] = sqrtf(fmaxf(0.0f, avar));
    g_imu_shadow.gyro_std_rads[sensor] = sqrtf(fmaxf(0.0f, gvar));
    if ((g_imu_shadow.accel_std_mps2[sensor] > IMU_SHADOW_CAL_ACCEL_STD_MPS2) ||
        (g_imu_shadow.gyro_std_rads[sensor] > IMU_SHADOW_CAL_GYRO_STD_RADS))
    {
      calibration_failure |= SHADOW_CAL_MOTION;
    }
  }
  if (calibration_failure != 0U)
  {
    g_imu_shadow.state = IMU_SHADOW_FAILED;
    return;
  }
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    ShadowSensor *s = &sensors[sensor];
    if ((calibration_mask & (1U << sensor)) == 0U) { continue; }
    for (axis = 0U; axis < 3U; ++axis)
    {
      g_imu_shadow.rest_accel_mps2[sensor][axis] = s->mean[axis];
      g_imu_shadow.gyro_bias_rads[sensor][axis] = s->mean[axis+3U];
    }
    /* Tilt is real: retain mean acceleration and estimate gravity orientation. */
    s->rest_vertical = IMU_SHADOW_GRAVITY_MPS2 - Shadow_Norm(s->mean);
    Shadow_Anchor(s, s->mean);
    (void)Shadow_Pose(sensor, s->mean, &s->mean[3], 0U);
  }
  reference[0] = g_imu_shadow.vertical_linear_mps2[1] - g_imu_shadow.vertical_linear_mps2[0];
  reference[1] = Shadow_Wrap(g_imu_shadow.roll_rad[1] - g_imu_shadow.roll_rad[0]);
  reference[2] = Shadow_Wrap(g_imu_shadow.pitch_rad[1] - g_imu_shadow.pitch_rad[0]);
  ++g_imu_shadow.calibration_id;
  g_imu_shadow.calibrated_mask = calibration_mask;
  g_imu_shadow.state = IMU_SHADOW_READY;
}

static void Shadow_PD(uint32_t now)
{
  float error[3], rate[3], demand[4], dt, alpha;
  uint32_t elapsed = now - g_imu_shadow.last_pd_ms;
  unsigned axis, motor;
  error[0] = g_imu_shadow.vertical_linear_mps2[1] - g_imu_shadow.vertical_linear_mps2[0] - reference[0];
  error[1] = Shadow_Wrap(g_imu_shadow.roll_rad[1] - g_imu_shadow.roll_rad[0] - reference[1]);
  error[2] = Shadow_Wrap(g_imu_shadow.pitch_rad[1] - g_imu_shadow.pitch_rad[0] - reference[2]);
  if (!pd_seen || elapsed == 0U || elapsed > ACTIVE_IMU_TIMEOUT_MS)
  {
    Shadow_ClearPrediction();
    previous_heave = error[0];
    g_imu_shadow.last_pd_ms = now;
    pd_seen = true;
    return;
  }
  dt = (float)elapsed * 0.001f;
  alpha = dt / (ACTIVE_DERIVATIVE_TAU_S + dt);
  rate[0] = g_imu_shadow.rate[0] + alpha*((error[0]-previous_heave)/dt - g_imu_shadow.rate[0]);
  rate[1] = sensors[1].gyro[0] - sensors[0].gyro[0];
  rate[2] = sensors[1].gyro[1] - sensors[0].gyro[1];
  previous_heave = error[0];
  alpha = dt / (ACTIVE_FILTER_TAU_S + dt);
  for (axis = 0U; axis < 3U; ++axis)
  {
    const float kp[3] = { ACTIVE_HEAVE_KP, ACTIVE_ROLL_KP, ACTIVE_PITCH_KP };
    const float kd[3] = { ACTIVE_HEAVE_KD, ACTIVE_ROLL_KD, ACTIVE_PITCH_KD };
    float target = -(kp[axis]*error[axis] + kd[axis]*rate[axis]);
    if (!isfinite(target)) { Shadow_ClearPrediction(); g_imu_shadow.flags |= SHADOW_NONFINITE; return; }
    g_imu_shadow.error[axis] = error[axis];
    g_imu_shadow.rate[axis] = rate[axis];
    g_imu_shadow.component[axis] += alpha*(target - g_imu_shadow.component[axis]);
  }
  demand[0] = g_imu_shadow.component[0] - g_imu_shadow.component[1] + g_imu_shadow.component[2];
  demand[1] = g_imu_shadow.component[0] + g_imu_shadow.component[1] + g_imu_shadow.component[2];
  demand[2] = g_imu_shadow.component[0] - g_imu_shadow.component[1] - g_imu_shadow.component[2];
  demand[3] = g_imu_shadow.component[0] + g_imu_shadow.component[1] - g_imu_shadow.component[2];
  for (motor = 0U; motor < 4U; ++motor)
  {
    float target = Shadow_Clamp(demand[motor], ACTIVE_MAX_DUTY);
    float old = g_imu_shadow.requested_duty[motor];
    if (fabsf(target) < ACTIVE_OUTPUT_DEADBAND) { target = 0.0f; }
    g_imu_shadow.requested_duty[motor] = old +
        Shadow_Clamp(target - old, ACTIVE_OUTPUT_SLEW_PER_S * dt);
    g_imu_shadow.selected_duty[motor] = 0.0f;
  }
  /* Alternate diagonals on NEW paired packets, not a fictitious 100 Hz seat stream. */
  g_imu_shadow.virtual_mask = g_imu_shadow.virtual_mask == 9U ? 6U : 9U;
  for (motor = 0U; motor < 4U; ++motor)
  {
    if ((g_imu_shadow.virtual_mask & (1U << motor)) != 0U)
    {
      g_imu_shadow.selected_duty[motor] = g_imu_shadow.requested_duty[motor];
    }
  }
  g_imu_shadow.last_pd_ms = now;
  g_imu_shadow.flags |= SHADOW_PREDICTION_VALID;
}

void ImuShadow_Update(uint32_t now_ms, const ImuShadowInput *chassis,
                      const ImuShadowInput *seat, bool outputs_off)
{
  const ImuShadowInput *input[2] = { chassis, seat };
  bool fresh[2] = { false, false }, updated[2] = { false, false };
  unsigned sensor;
  g_imu_shadow.time_ms = now_ms;
  g_imu_shadow.flags &= SHADOW_PREDICTION_VALID;
  if (!outputs_off) { g_imu_shadow.flags |= SHADOW_OUTPUT_NOT_OFF; }
  for (sensor = 0U; sensor < 2U; ++sensor)
  {
    ShadowSensor *s = &sensors[sensor];
    float accel[3], gyro[3];
    const ImuShadowInput *in = input[sensor];
    uint32_t timeout = sensor == 0U ? IMU_DATA_TIMEOUT_MS : ACTIVE_IMU_TIMEOUT_MS;
    uint32_t age = in == NULL ? UINT32_MAX : now_ms - in->timestamp_ms;
    g_imu_shadow.age_ms[sensor] = age;
    if (in != NULL && in->valid && age <= timeout)
    {
      if (!Shadow_Map(in, sensor, accel, gyro)) { g_imu_shadow.flags |= SHADOW_NONFINITE; }
      else { fresh[sensor] = true; g_imu_shadow.flags |= 1U << sensor; }
    }
    if (fresh[sensor] && (!s->seen || in->sequence != s->sequence))
    {
      uint32_t dt = s->seen ? in->timestamp_ms - s->time_ms : 0U;
      g_imu_shadow.dt_ms[sensor] = dt;
      s->time_ms = in->timestamp_ms;
      s->sequence = in->sequence;
      s->seen = true;
      updated[sensor] = true;
      if (g_imu_shadow.state == IMU_SHADOW_CALIBRATING) {
        if ((calibration_mask & (1U << sensor)) != 0U) { Shadow_Collect(sensor, accel, gyro); }
      }
      else if (g_imu_shadow.state == IMU_SHADOW_READY && !Shadow_Pose(sensor, accel, gyro, dt))
      {
        fresh[sensor] = false;
        g_imu_shadow.flags &= ~(1U << sensor);
        g_imu_shadow.flags |= SHADOW_NONFINITE;
        s->pose_valid = false;
      }
    }
    if ((g_imu_shadow.dt_ms[sensor] > IMU_SHADOW_RATE_WARNING_MS) ||
        (age > IMU_SHADOW_RATE_WARNING_MS))
    {
      g_imu_shadow.flags |= sensor == 0U ? SHADOW_CHASSIS_RATE_LOW : SHADOW_SEAT_RATE_LOW;
    }
    if (s->accel_rejected) { g_imu_shadow.flags |= SHADOW_ACCEL_REJECTED; }
    if (!fresh[sensor]) { s->pose_valid = false; }
  }
  if (fresh[0] && fresh[1])
  {
    uint32_t a = chassis->timestamp_ms - seat->timestamp_ms;
    uint32_t b = seat->timestamp_ms - chassis->timestamp_ms;
    g_imu_shadow.rx_skew_ms = a < b ? a : b;
    if (g_imu_shadow.rx_skew_ms > IMU_SHADOW_MAX_RX_SKEW_MS) { g_imu_shadow.flags |= SHADOW_RX_SKEW; }
  }
  else { g_imu_shadow.rx_skew_ms = UINT32_MAX; }
  if (g_imu_shadow.state == IMU_SHADOW_CALIBRATING)
  {
    for (sensor = 0U; sensor < 2U; ++sensor) {
      if ((calibration_mask & (1U << sensor)) != 0U && !fresh[sensor]) {
        calibration_failure |= SHADOW_CAL_STALE;
      }
    }
    if (!outputs_off) { calibration_failure |= SHADOW_OUTPUT_NOT_OFF; }
    if (calibration_mask == 3U && (g_imu_shadow.flags & SHADOW_NONFINITE) != 0U) {
      calibration_failure |= SHADOW_NONFINITE;
    }
    if ((now_ms - g_imu_shadow.calibration_start_ms) >= IMU_SHADOW_CALIBRATION_MS)
    {
      Shadow_FinishCalibration();
    }
  }
  g_imu_shadow.flags |= calibration_failure;
  if (g_imu_shadow.state == IMU_SHADOW_READY) { g_imu_shadow.flags |= SHADOW_CALIBRATED; }
  if ((g_imu_shadow.state != IMU_SHADOW_READY) || g_imu_shadow.calibrated_mask != 3U || !outputs_off ||
      !fresh[0] || !fresh[1] || !sensors[0].pose_valid || !sensors[1].pose_valid ||
      ((g_imu_shadow.flags & SHADOW_NONFINITE) != 0U))
  {
    Shadow_ClearPrediction();
    return;
  }
  if (updated[1])
  {
    if (g_imu_shadow.rx_skew_ms <= IMU_SHADOW_MAX_RX_SKEW_MS) { Shadow_PD(now_ms); }
    else { Shadow_ClearPrediction(); }
  }
  if (pd_seen && (now_ms - g_imu_shadow.last_pd_ms > ACTIVE_IMU_TIMEOUT_MS))
  {
    Shadow_ClearPrediction();
  }
}
