/* Portable model regression. No HAL, serial, motor, or target board access.
 * Example: cc -std=c11 -Wall -Wextra -Werror -I2026_Capstone/Inc
 *          tools/test_imu_shadow.c 2026_Capstone/Src/imu_shadow.c -lm -o shadow-test
 * Run the host executable, not on the STM32.
 */
#include "imu_shadow.h"
#include "app_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static ImuShadowInput body, seat;

static void reset_inputs(uint32_t now)
{
  body = (ImuShadowInput) { .accel_mps2 = {0, 0, -IMU_SHADOW_GRAVITY_MPS2},
      .timestamp_ms = now, .sequence = now, .valid = true };
  seat = (ImuShadowInput) { .accel_mps2 = {0, 0, IMU_SHADOW_GRAVITY_MPS2},
      .timestamp_ms = now, .sequence = 1U, .valid = true };
  ImuShadow_Init();
  ImuShadow_Update(now, &body, &seat, true);
}

static void calibrate(uint32_t now, bool moving)
{
  unsigned i;
  assert(ImuShadow_BeginCalibration(now));
  for (i = 1U; i <= 500U; ++i)
  {
    uint32_t tick = now + i*10U;
    body.timestamp_ms = tick;
    body.sequence = tick;
    if (moving) { body.gyro_rads[0] = 0.4f; }
    if ((i % 20U) == 0U) { seat.timestamp_ms = tick; ++seat.sequence; }
    ImuShadow_Update(tick, &body, &seat, true);
    /* Repeated task invocation must not double-count this sample. */
    ImuShadow_Update(tick, &body, &seat, true);
  }
}

static void fresh_pair(uint32_t tick)
{
  body.timestamp_ms = tick;
  body.sequence = tick;
  seat.timestamp_ms = tick;
  ++seat.sequence;
  ImuShadow_Update(tick, &body, &seat, true);
}

static void test_bias_mapping_dedup_and_rest(void)
{
  reset_inputs(100U);
  body.gyro_rads[0] = -0.050f;
  body.gyro_rads[1] = 0.002f;
  body.gyro_rads[2] = 0.035f;
  seat.gyro_rads[0] = 0.003f;
  seat.gyro_rads[1] = 0.001f;
  seat.gyro_rads[2] = -0.002f;
  calibrate(100U, false);
  assert(g_imu_shadow.state == IMU_SHADOW_READY);
  assert(g_imu_shadow.calibration_samples[0] == 500U);
  assert(g_imu_shadow.calibration_samples[1] == 25U);
  assert(fabsf(g_imu_shadow.gyro_bias_rads[0][0] + 0.002f) < 0.00001f);
  assert(fabsf(g_imu_shadow.gyro_bias_rads[0][1] + 0.050f) < 0.00001f);
  assert(fabsf(g_imu_shadow.gyro_bias_rads[1][0] + 0.001f) < 0.00001f);
  assert(fabsf(g_imu_shadow.gyro_bias_rads[1][2] - 0.002f) < 0.00001f);
  fresh_pair(5110U);
  fresh_pair(5310U);
  assert((g_imu_shadow.flags & SHADOW_PREDICTION_VALID) != 0U);
  assert((g_imu_shadow.flags & SHADOW_SEAT_RATE_LOW) != 0U);
  assert(fabsf(g_imu_shadow.error[0]) < 0.0001f);
  assert(fabsf(g_imu_shadow.error[1]) < 0.0001f);
  assert(fabsf(g_imu_shadow.error[2]) < 0.0001f);
  for (unsigned motor = 0U; motor < 4U; ++motor) { assert(g_imu_shadow.selected_duty[motor] == 0.0f); }
}

static void test_tilt_is_not_accel_bias(void)
{
  reset_inputs(100U);
  float roll = 0.15f, pitch = -0.10f;
  float common[3] = { IMU_SHADOW_GRAVITY_MPS2*sinf(pitch),
      -IMU_SHADOW_GRAVITY_MPS2*sinf(roll)*cosf(pitch),
      -IMU_SHADOW_GRAVITY_MPS2*cosf(roll)*cosf(pitch) };
  body.accel_mps2[0] = common[1]; body.accel_mps2[1] = -common[0]; body.accel_mps2[2] = common[2];
  seat.accel_mps2[0] = -common[1]; seat.accel_mps2[1] = -common[0]; seat.accel_mps2[2] = -common[2];
  calibrate(100U, false);
  assert(g_imu_shadow.state == IMU_SHADOW_READY);
  assert(fabsf(g_imu_shadow.roll_rad[0] - roll) < 0.0001f);
  assert(fabsf(g_imu_shadow.pitch_rad[1] - pitch) < 0.0001f);
  assert(fabsf(g_imu_shadow.rest_accel_mps2[0][0] - common[0]) < 0.0001f);
  assert(fabsf(g_imu_shadow.vertical_linear_mps2[0]) < 0.0001f);
  fresh_pair(5110U); fresh_pair(5310U);
  assert(fabsf(g_imu_shadow.error[0]) < 0.0001f);
}

static void test_motion_stale_and_nonfinite(void)
{
  reset_inputs(100U);
  calibrate(100U, true);
  assert(g_imu_shadow.state == IMU_SHADOW_FAILED);
  assert((g_imu_shadow.flags & SHADOW_CAL_MOTION) != 0U);
  assert(g_imu_shadow.virtual_mask == 0U);
  reset_inputs(100U); calibrate(100U, false);
  fresh_pair(5110U); fresh_pair(5310U);
  ImuShadow_Update(5911U, &body, &seat, true);
  assert((g_imu_shadow.flags & SHADOW_PREDICTION_VALID) == 0U);
  assert(g_imu_shadow.virtual_mask == 0U);
  seat.accel_mps2[0] = NAN;
  fresh_pair(5920U);
  assert((g_imu_shadow.flags & SHADOW_NONFINITE) != 0U);
  assert((g_imu_shadow.flags & SHADOW_PREDICTION_VALID) == 0U);
}

static void test_dynamic_sign_pair_bounds_and_lock(void)
{
  reset_inputs(100U); calibrate(100U, false);
  fresh_pair(5110U);
  /* Seat common +roll => raw -Y gyro, clockwise positive in FRD. */
  for (unsigned i = 1U; i <= 40U; ++i)
  {
    float roll = (float)i*0.002f;
    seat.gyro_rads[1] = -0.2f;
    seat.accel_mps2[0] = IMU_SHADOW_GRAVITY_MPS2*sinf(roll);
    seat.accel_mps2[2] = IMU_SHADOW_GRAVITY_MPS2*cosf(roll);
    fresh_pair(5110U + i*10U);
  }
  assert(g_imu_shadow.error[1] > 0.04f);
  assert(g_imu_shadow.requested_duty[0] > 0.0f);
  assert(g_imu_shadow.requested_duty[1] < 0.0f);
  unsigned nonzero = 0U;
  for (unsigned motor = 0U; motor < 4U; ++motor)
  {
    assert(fabsf(g_imu_shadow.requested_duty[motor]) <= ACTIVE_MAX_DUTY + 0.0001f);
    if (g_imu_shadow.selected_duty[motor] != 0.0f) { ++nonzero; }
  }
  assert(nonzero <= MOTOR_MAX_SIMULTANEOUS_DRIVE);
  /* New seat packet with >50 ms skew must invalidate the previous prediction. */
  seat.timestamp_ms = 5580U;
  ++seat.sequence;
  ImuShadow_Update(5580U, &body, &seat, true);
  assert((g_imu_shadow.flags & SHADOW_RX_SKEW) != 0U);
  assert((g_imu_shadow.flags & SHADOW_PREDICTION_VALID) == 0U);
  assert(g_imu_shadow.virtual_mask == 0U);
  fresh_pair(5590U);
  fresh_pair(5600U);
  ImuShadow_Update(5602U, &body, &seat, false);
  assert((g_imu_shadow.flags & SHADOW_OUTPUT_NOT_OFF) != 0U);
  assert(g_imu_shadow.virtual_mask == 0U);
}

static void test_calibration_failures_cancel_and_tick_wrap(void)
{
  reset_inputs(100U);
  assert(ImuShadow_BeginCalibration(100U));
  ImuShadow_CancelCalibration();
  assert(g_imu_shadow.state == IMU_SHADOW_UNCALIBRATED);
  assert(ImuShadow_BeginCalibration(102U));
  ImuShadow_Update(5102U, &body, &seat, true);
  assert(g_imu_shadow.state == IMU_SHADOW_FAILED);
  assert((g_imu_shadow.flags & SHADOW_CAL_STALE) != 0U);
  assert((g_imu_shadow.flags & SHADOW_CAL_SAMPLES) != 0U);
  reset_inputs(UINT32_MAX - 2500U);
  calibrate(UINT32_MAX - 2500U, false);
  assert(g_imu_shadow.state == IMU_SHADOW_READY);
}

static void test_body_feedback_export_while_output_on(void)
{
  reset_inputs(100U); calibrate(100U, false);
  body.timestamp_ms = body.sequence = 5110U;
  body.gyro_rads[0] = 0.1f;
  body.gyro_rads[1] = -0.2f;
  body.gyro_rads[2] = 0.3f;
  seat.valid = false; /* Slow/missing seat must not stop body pose publication. */
  ImuShadow_Update(5110U, &body, &seat, false);
  assert(g_imu_shadow.pose_time_ms[0] == 5110U);
  assert((g_imu_shadow.flags & SHADOW_CHASSIS_FRESH) != 0U);
  assert(fabsf(g_imu_shadow.angular_rate_rads[0][0] - 0.2f) < 0.00001f);
  assert(fabsf(g_imu_shadow.angular_rate_rads[0][1] - 0.1f) < 0.00001f);
  assert(fabsf(g_imu_shadow.angular_rate_rads[0][2] - 0.3f) < 0.00001f);
  float roll = g_imu_shadow.roll_rad[0];
  ImuShadow_Update(5111U, &body, &seat, false);
  assert(g_imu_shadow.pose_time_ms[0] == 5110U);
  assert(g_imu_shadow.roll_rad[0] == roll);
  assert(g_imu_shadow.virtual_mask == 0U);
}

static void test_body_only_boot_calibration(void)
{
  for (unsigned scenario = 0U; scenario < 4U; ++scenario) {
    reset_inputs(100U);
    seat.valid = false;
    ImuShadow_Update(100U, &body, &seat, true);
    assert(!ImuShadow_BeginCalibration(100U)); /* Dual still requires both sensors. */
    assert(ImuShadow_BeginBodyCalibration(100U));
    for (unsigned i = 1U; i <= 500U; ++i) {
      uint32_t tick = 100U+i*10U;
      body.timestamp_ms = body.sequence = tick;
      if (scenario == 1U) body.gyro_rads[0] = 0.4f;
      if (scenario == 2U && i == 50U) body.valid = false;
      else body.valid = true;
      seat.valid = scenario == 3U; seat.timestamp_ms = tick; ++seat.sequence;
      seat.accel_mps2[0] = NAN; /* Optional bad seat cannot poison body calibration. */
      ImuShadow_Update(tick, &body, &seat, true);
    }
    if (scenario == 1U || scenario == 2U) {
      assert(g_imu_shadow.state == IMU_SHADOW_FAILED && g_imu_shadow.calibrated_mask == 0U);
    } else {
      assert(g_imu_shadow.state == IMU_SHADOW_READY && g_imu_shadow.calibrated_mask == 1U);
      assert(g_imu_shadow.calibration_samples[0] == 500U);
      assert(g_imu_shadow.calibration_samples[1] == 0U);
      assert(g_imu_shadow.virtual_mask == 0U);
      fresh_pair(5110U);
      assert(g_imu_shadow.pose_time_ms[0] == 5110U);
      assert((g_imu_shadow.flags & SHADOW_PREDICTION_VALID) == 0U);
    }
  }
}

int main(void)
{
  test_bias_mapping_dedup_and_rest();
  test_tilt_is_not_accel_bias();
  test_motion_stale_and_nonfinite();
  test_dynamic_sign_pair_bounds_and_lock();
  test_calibration_failures_cancel_and_tick_wrap();
  test_body_feedback_export_while_output_on();
  test_body_only_boot_calibration();
  puts("IMU shadow model regressions passed");
  return 0;
}
