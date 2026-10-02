#ifndef IMU_SHADOW_H
#define IMU_SHADOW_H

#include <stdbool.h>
#include <stdint.h>

/* Independent of HAL and the motor driver: all duties here are predictions. */
typedef enum
{
  IMU_SHADOW_UNCALIBRATED = 0,
  IMU_SHADOW_CALIBRATING,
  IMU_SHADOW_READY,
  IMU_SHADOW_FAILED
} ImuShadowState;

enum
{
  SHADOW_CHASSIS_FRESH = 1U << 0,
  SHADOW_SEAT_FRESH = 1U << 1,
  SHADOW_CALIBRATED = 1U << 2,
  SHADOW_PREDICTION_VALID = 1U << 3,
  SHADOW_CHASSIS_RATE_LOW = 1U << 4,
  SHADOW_SEAT_RATE_LOW = 1U << 5,
  SHADOW_RX_SKEW = 1U << 6,
  SHADOW_ACCEL_REJECTED = 1U << 7,
  SHADOW_NONFINITE = 1U << 8,
  SHADOW_OUTPUT_NOT_OFF = 1U << 9,
  SHADOW_CAL_MOTION = 1U << 10,
  SHADOW_CAL_SAMPLES = 1U << 11,
  SHADOW_CAL_STALE = 1U << 12
};

typedef struct
{
  float accel_mps2[3]; /* Raw installed axes; mapped exactly once internally. */
  float gyro_rads[3];
  uint32_t timestamp_ms;
  uint32_t sequence; /* Chassis: sample tick. Seat: UART command sequence. */
  bool valid;
} ImuShadowInput;

typedef struct
{
  uint32_t time_ms;
  uint32_t state;
  uint32_t flags;
  uint32_t calibration_id;
  uint32_t calibration_start_ms;
  uint32_t calibrated_mask; /* bit0 chassis, bit1 seat; body-only boot = 1. */
  uint32_t calibration_samples[2];
  uint32_t dt_ms[2];
  uint32_t age_ms[2];
  uint32_t rx_skew_ms;
  uint32_t last_pd_ms;
  float gyro_bias_rads[2][3]; /* Common +X forward, +Y right, +Z down. */
  float rest_accel_mps2[2][3]; /* Gravity/tilt retained, NOT accel bias. */
  float accel_std_mps2[2];
  float gyro_std_rads[2];
  float quaternion[2][4]; /* [w,x,y,z], common body -> world. */
  float roll_rad[2];
  float pitch_rad[2];
  float angular_rate_rads[2][3]; /* Mapped, stationary gyro bias removed. */
  uint32_t pose_time_ms[2]; /* Actual sample used for this sensor's pose/rate. */
  float vertical_linear_mps2[2]; /* World +Z down, rest offset removed. */
  float error[3]; /* heave m/s^2, roll rad, pitch rad. */
  float rate[3]; /* heave m/s^3, roll rad/s, pitch rad/s. */
  float component[3];
  float requested_duty[4]; /* FL/FR/RL/RR; pre-pair virtual demands. */
  float selected_duty[4]; /* Virtual pair only, NEVER applied to hardware. */
  uint32_t virtual_mask;
} ImuShadowSnapshot;

extern volatile ImuShadowSnapshot g_imu_shadow;

void ImuShadow_Init(void);
bool ImuShadow_BeginCalibration(uint32_t now_ms);
bool ImuShadow_BeginBodyCalibration(uint32_t now_ms);
void ImuShadow_CancelCalibration(void);
void ImuShadow_Update(uint32_t now_ms, const ImuShadowInput *chassis,
                      const ImuShadowInput *seat, bool outputs_off);

#endif
