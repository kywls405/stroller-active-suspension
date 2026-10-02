#include "body_pd.h"
#include "app_config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float BodyPd_Clamp(float value, float limit)
{
  return fmaxf(-limit, fminf(value, limit));
}

bool BodyPd_Init(BodyPdContext *context, float kp, float kd)
{
  if (context == NULL || !isfinite(kp) || !isfinite(kd) ||
      kp <= 0.0f || kp > BODY_PD_MAX_KP || kd < 0.0f || kd > BODY_PD_MAX_KD)
  { return false; }
  memset(context, 0, sizeof(*context));
  context->kp = kp;
  context->kd = kd;
  return true;
}

bool BodyPd_Step(BodyPdContext *context, BodyPdMode mode, uint32_t sample_ms,
                 const float pose_deg[2], const float target_deg[2],
                 const float rate_dps[2], BodyPdDecision *decision)
{
  static const float response[2][2] = {
    {BODY_PD_FLRR_ROLL_RESPONSE, BODY_PD_FLRR_PITCH_RESPONSE},
    {BODY_PD_FRRL_ROLL_RESPONSE, BODY_PD_FRRL_PITCH_RESPONSE}
  };
  static const uint8_t masks[2] = {9U, 6U};
  float best_score = 0.0f, projected = 0.0f;
  uint32_t dt;
  unsigned axis, selected = 0U;
  bool quiet = true;
  bool start_angle = false, start_rate = false;
  if (decision == NULL) { return false; }
  memset(decision, 0, sizeof(*decision));
  if (context == NULL || pose_deg == NULL || target_deg == NULL ||
      rate_dps == NULL || (unsigned)mode > (unsigned)BODY_PD_PD ||
      !isfinite(context->kp) || !isfinite(context->kd) ||
      context->kp <= 0.0f || context->kp > BODY_PD_MAX_KP ||
      context->kd < 0.0f || context->kd > BODY_PD_MAX_KD) { return false; }
  dt = sample_ms - context->last_sample_ms;
  if (context->seen && dt > BODY_PD_FRESH_MS) { return false; }
  for (axis = 0U; axis < 2U; ++axis)
  {
    if (!isfinite(pose_deg[axis]) || !isfinite(target_deg[axis]) ||
        !isfinite(rate_dps[axis]) || fabsf(rate_dps[axis]) >
            (context->web ? BODY_WEB_MAX_RATE_DPS : BODY_PD_MAX_RATE_DPS))
    { return false; }
  }
  for (axis = 0U; axis < 2U; ++axis)
  {
    float alpha = (float)dt * 0.001f /
        ((context->web ? BODY_WEB_RATE_TAU_S : BODY_PD_RATE_TAU_S) + (float)dt * 0.001f);
    if (!context->seen) { context->filtered_rate_dps[axis] = rate_dps[axis]; }
    else { context->filtered_rate_dps[axis] += alpha *
        (rate_dps[axis] - context->filtered_rate_dps[axis]); }
    decision->error_deg[axis] = pose_deg[axis] - target_deg[axis];
    decision->rate_dps[axis] = context->filtered_rate_dps[axis];
    if (!isfinite(decision->error_deg[axis]) || !isfinite(decision->rate_dps[axis])) { return false; }
    float control_error = decision->error_deg[axis];
    if (context->web) {
      control_error = copysignf(fmaxf(0.0f, fabsf(control_error)-BODY_WEB_STOP_DEG), control_error);
      if (fabsf(decision->error_deg[axis]) >= BODY_WEB_START_DEG) { start_angle = true; }
      /* A single gyro spike plus filter decay is not a sustained fast tilt. */
      if (mode == BODY_PD_PD && fabsf(rate_dps[axis]) >= BODY_WEB_START_RATE_DPS &&
          fabsf(decision->rate_dps[axis]) >= BODY_WEB_START_RATE_DPS) { start_rate = true; }
    }
    decision->demand_dps[axis] = BodyPd_Clamp(
        -context->kp * control_error -
        (mode == BODY_PD_PD ? context->kd * decision->rate_dps[axis] : 0.0f),
        context->web ? BODY_WEB_MAX_DEMAND_DPS : BODY_PD_MAX_DEMAND_DPS);
    if (!isfinite(decision->demand_dps[axis])) { return false; }
    if (fabsf(decision->error_deg[axis]) > (context->web ? BODY_WEB_STOP_DEG : BODY_PD_DEADBAND_DEG) ||
        (mode == BODY_PD_PD && fabsf(decision->rate_dps[axis]) >
            (context->web ? BODY_WEB_STOP_RATE_DPS : BODY_PD_RATE_DEADBAND_DPS)))
    { quiet = false; }
  }
  context->seen = true;
  context->last_sample_ms = sample_ms;
  if (context->web) {
    if (quiet) {
      context->correction_active = context->start_pending = context->rate_pending = false;
      context->selected_mask = 0U;
      return true;
    }
    if (!context->correction_active) {
      if (start_angle && !context->start_pending) { context->start_since_ms = sample_ms; }
      if (start_rate && !context->rate_pending) { context->rate_since_ms = sample_ms; }
      context->start_pending = start_angle; context->rate_pending = start_rate;
      context->correction_active =
          (start_angle && (uint32_t)(sample_ms-context->start_since_ms) >= BODY_WEB_START_HOLD_MS) ||
          (start_rate && (uint32_t)(sample_ms-context->rate_since_ms) >= BODY_WEB_RATE_HOLD_MS);
      if (!context->correction_active) { return true; }
    }
  } else if (quiet) { return true; }
  /* Select the measured pair best aligned with the desired correction, not
   * an unverified ideal corner mixer. Only one pair may act at a time. */
  for (unsigned pair = 0U; pair < 2U; ++pair)
  {
    float norm2 = response[pair][0]*response[pair][0] + response[pair][1]*response[pair][1];
    float dot = decision->demand_dps[0]*response[pair][0] + decision->demand_dps[1]*response[pair][1];
    float score = dot*dot / norm2;
    if (score > best_score) { best_score = score; projected = dot / norm2; selected = pair; }
  }
  if (best_score < 0.0004f) { return true; }
  if (context->web && context->selected_mask != 0U && masks[selected] != context->selected_mask) {
    unsigned previous = context->selected_mask == masks[0] ? 0U : 1U;
    float norm2 = response[previous][0]*response[previous][0] + response[previous][1]*response[previous][1];
    float dot = decision->demand_dps[0]*response[previous][0] + decision->demand_dps[1]*response[previous][1];
    if (best_score < BODY_WEB_PAIR_SWITCH_RATIO * dot*dot/norm2) {
      selected = previous; projected = dot/norm2;
    }
  }
  decision->projected_duty = BodyPd_Clamp(projected,
      context->web ? BODY_WEB_MAX_DUTY : MOTOR_RESPONSE_MAX_DUTY);
  decision->mask = masks[selected];
  if (context->web) {
    if (fabsf(decision->projected_duty) < BODY_WEB_DIRECTION_DEADBAND) {
      decision->mask = 0U; return true;
    }
    context->selected_mask = decision->mask;
    decision->signed_duty = projected > 0.0f ? BODY_WEB_PULSE_DUTY : -BODY_WEB_PULSE_DUTY;
    /* Outer feedback is chassis pose/rate. This timed inner command does
     * not measure motor rotation: unreliable encoders remain report-only.
     * The time floor is provisional, not a minimum movement or forced hold. */
    decision->pulse_ms = (uint32_t)((float)BODY_WEB_MAX_PULSE_MS *
        fabsf(decision->projected_duty)/BODY_WEB_MAX_DUTY + 0.5f);
    if (decision->pulse_ms < BODY_WEB_MIN_PULSE_MS) { decision->pulse_ms = BODY_WEB_MIN_PULSE_MS; }
    if (decision->pulse_ms > BODY_WEB_MAX_PULSE_MS) { decision->pulse_ms = BODY_WEB_MAX_PULSE_MS; }
    return true; /* Pulse demand only; repetition/exposure belong to the driver. */
  }
  decision->signed_duty = projected > 0.0f ? MOTOR_RESPONSE_MAX_DUTY : -MOTOR_RESPONSE_MAX_DUTY;
  decision->pulse_ms = mode == BODY_PD_VERIFY ? BODY_PD_MAX_PULSE_MS :
      (uint32_t)((float)BODY_PD_MAX_PULSE_MS *
                fabsf(decision->projected_duty) / MOTOR_RESPONSE_MAX_DUTY + 0.5f);
  if (decision->pulse_ms < BODY_PD_MIN_PULSE_MS) { decision->pulse_ms = BODY_PD_MIN_PULSE_MS; }
  if (decision->pulse_ms > BODY_PD_MAX_PULSE_MS) { decision->pulse_ms = BODY_PD_MAX_PULSE_MS; }
  return true;
}

bool BodyPd_InitWeb(BodyPdContext *context, float kp, float kd)
{
  if (!BodyPd_Init(context, kp, kd)) { return false; }
  context->web = true;
  return true;
}
