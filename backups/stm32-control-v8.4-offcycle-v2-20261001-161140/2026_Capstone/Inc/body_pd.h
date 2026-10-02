#ifndef BODY_PD_H
#define BODY_PD_H

#include <stdbool.h>
#include <stdint.h>

/* Pure calculation. No HAL/motor access; the commissioning lease owns output. */
typedef enum { BODY_PD_VERIFY = 0, BODY_PD_P, BODY_PD_PD } BodyPdMode;
typedef struct
{
  float kp; /* 1/s: angle error -> desired angular rate. */
  float kd; /* angular rate damping, dimensionless. */
  float filtered_rate_dps[2];
  uint32_t last_sample_ms;
  bool seen;
  bool web;
  bool correction_active, start_pending, rate_pending;
  uint32_t start_since_ms, rate_since_ms;
  uint8_t selected_mask;
} BodyPdContext;
typedef struct
{
  float error_deg[2];
  float rate_dps[2];
  float demand_dps[2];
  float projected_duty;
  float signed_duty;
  uint32_t pulse_ms;
  uint8_t mask; /* 0 (OFF), 9 (FL+RR), or 6 (FR+RL). */
} BodyPdDecision;

bool BodyPd_Init(BodyPdContext *context, float kp, float kd);
bool BodyPd_InitWeb(BodyPdContext *context, float kp, float kd);
bool BodyPd_Step(BodyPdContext *context, BodyPdMode mode, uint32_t sample_ms,
                 const float pose_deg[2], const float target_deg[2],
                 const float rate_dps[2], BodyPdDecision *decision);

#endif
