#include "body_pd.h"
#include "app_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_direction_and_damping(void)
{
  BodyPdContext c;
  BodyPdDecision d;
  float pose[2] = {0.0f, 0.0f}, target[2] = {0.5f, 0.0f}, rate[2] = {0.0f, 0.0f};
  assert(BodyPd_Init(&c, BODY_PD_DEFAULT_KP, BODY_PD_DEFAULT_KD));
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  assert(d.mask == 6U && d.signed_duty == 0.4f && d.pulse_ms == 100U);
  target[0] = -0.5f;
  assert(BodyPd_Step(&c, BODY_PD_P, 110U, pose, target, rate, &d));
  assert(d.mask == 6U && d.signed_duty == -0.4f);
  target[0] = 0.0f; target[1] = 0.5f;
  assert(BodyPd_Step(&c, BODY_PD_VERIFY, 120U, pose, target, rate, &d));
  assert(d.mask == 9U && d.signed_duty > 0.0f && d.pulse_ms == 100U);
  target[1] = -0.5f;
  assert(BodyPd_Step(&c, BODY_PD_VERIFY, 130U, pose, target, rate, &d));
  assert(d.mask == 9U && d.signed_duty < 0.0f);

  target[1] = 0.0f;
  rate[0] = 10.0f;
  assert(BodyPd_Init(&c, 4.0f, 0.2f));
  assert(BodyPd_Step(&c, BODY_PD_P, 100U, pose, target, rate, &d));
  assert(d.mask == 0U); /* P alone ignores rate. */
  assert(BodyPd_Init(&c, 4.0f, 0.2f));
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  assert(d.demand_dps[0] < 0.0f && d.signed_duty < 0.0f); /* D opposes motion. */
  float held = c.filtered_rate_dps[0];
  rate[0] = -10.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  assert(c.filtered_rate_dps[0] == held); /* Same timestamp: no double integration. */
}

static void test_limits_and_clock(void)
{
  BodyPdContext c;
  BodyPdDecision d;
  float pose[2] = {0.0f, 0.0f}, target[2] = {0.1f, 0.1f}, rate[2] = {0.0f, 0.0f};
  assert(!BodyPd_Init(&c, NAN, 0.2f));
  assert(!BodyPd_Init(&c, 0.0f, 0.2f));
  assert(!BodyPd_Init(&c, 11.0f, 0.2f));
  assert(!BodyPd_Init(&c, 4.0f, -0.2f));
  assert(!BodyPd_Init(&c, 4.0f, INFINITY));
  assert(BodyPd_Init(&c, 4.0f, 0.2f));
  assert(BodyPd_Step(&c, BODY_PD_PD, UINT32_MAX-4U, pose, target, rate, &d));
  assert(d.mask == 0U);
  target[0] = 1.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 5U, pose, target, rate, &d));
  assert(fabsf(d.signed_duty) <= 0.4f && d.pulse_ms <= 100U && d.pulse_ms >= 20U);
  assert(!BodyPd_Step(&c, BODY_PD_PD, 36U, pose, target, rate, &d));
  assert(d.mask == 0U);
  assert(BodyPd_Init(&c, 4.0f, 0.2f));
  assert(!BodyPd_Step(&c, (BodyPdMode)-1, 0U, pose, target, rate, &d));
  assert(!BodyPd_Step(&c, (BodyPdMode)3, 0U, pose, target, rate, &d));
  pose[0] = NAN;
  assert(!BodyPd_Step(&c, BODY_PD_PD, 0U, pose, target, rate, &d));
  assert(d.mask == 0U);
}

static void test_web_hysteresis_persistence_and_pulse(void)
{
  BodyPdContext c;
  BodyPdDecision d;
  float pose[2] = {-0.5f, 0}, target[2] = {0, 0}, rate[2] = {0, 0};
  assert(BodyPd_InitWeb(&c, BODY_WEB_DEFAULT_KP, BODY_WEB_DEFAULT_KD));
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  assert(c.web && d.mask == 0U && !c.correction_active);
  pose[0] = -(BODY_WEB_START_DEG-0.1f);
  for (unsigned n = 0U; n < 50U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, 110U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U); /* Sub-start tilt never triggers, however persistent. */
  }
  pose[0] = -2.5f;
  for (unsigned n = 0U; n < BODY_WEB_START_HOLD_MS/10U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, 610U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U);
  }
  uint32_t admitted_ms = 610U+BODY_WEB_START_HOLD_MS;
  assert(BodyPd_Step(&c, BODY_PD_PD, admitted_ms, pose, target, rate, &d));
  assert(c.correction_active && d.mask == 6U && d.signed_duty == 0.4f);
  assert(d.pulse_ms == BODY_WEB_MAX_PULSE_MS);
  pose[0] = -(BODY_WEB_START_DEG+BODY_WEB_STOP_DEG)*0.5f;
  assert(BodyPd_Step(&c, BODY_PD_PD, admitted_ms+10U, pose, target, rate, &d));
  assert(c.correction_active && d.mask != 0U && d.pulse_ms <= BODY_WEB_MAX_PULSE_MS);
  pose[0] = -(BODY_WEB_STOP_DEG-0.01f);
  assert(BodyPd_Step(&c, BODY_PD_PD, admitted_ms+20U, pose, target, rate, &d));
  assert(!c.correction_active && d.mask == 0U && d.pulse_ms == 0U);
  pose[0] = -(BODY_WEB_START_DEG+BODY_WEB_STOP_DEG)*0.5f;
  assert(BodyPd_Step(&c, BODY_PD_PD, admitted_ms+30U, pose, target, rate, &d));
  assert(!c.correction_active && d.mask == 0U); /* No edge chatter. */

  assert(BodyPd_InitWeb(&c, BODY_WEB_DEFAULT_KP, BODY_WEB_DEFAULT_KD));
  pose[0] = 0.0f;
  rate[0] = 30.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  for (unsigned n = 1U; n <= 5U; ++n)
    assert(BodyPd_Step(&c, BODY_PD_PD, 100U+n*10U, pose, target, rate, &d));
  assert(c.correction_active && d.signed_duty == -0.4f && d.pulse_ms <= BODY_WEB_MAX_PULSE_MS);
  rate[0] = 0.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 160U, pose, target, rate, &d));
  assert(fabsf(c.filtered_rate_dps[0] - 26.666666f) < 0.001f);
  rate[0] = 61.0f;
  assert(!BodyPd_Step(&c, BODY_PD_PD, 170U, pose, target, rate, &d));
  assert(d.mask == 0U);

  assert(BodyPd_InitWeb(&c, 3.0f, 0.15f));
  pose[0] = -2.5f; rate[0] = 0.0f;
  uint32_t start = UINT32_MAX-99U;
  for (unsigned n = 0U; n <= BODY_WEB_START_HOLD_MS/10U; ++n)
    assert(BodyPd_Step(&c, BODY_PD_PD, start+n*10U, pose, target, rate, &d));
  assert(c.correction_active && d.pulse_ms == BODY_WEB_MAX_PULSE_MS); /* Persistence survives tick wrap. */
}

static void test_web_interrupted_trigger_and_single_rate_spike(void)
{
  BodyPdContext c;
  BodyPdDecision d;
  float pose[2] = {-2.5f, 0}, target[2] = {0, 0}, rate[2] = {0, 0};
  assert(BodyPd_InitWeb(&c, 3.0f, 0.15f));
  for (unsigned n = 0U; n < BODY_WEB_START_HOLD_MS/10U; ++n)
    assert(BodyPd_Step(&c, BODY_PD_PD, 100U+n*10U, pose, target, rate, &d));
  pose[0] = -(BODY_WEB_START_DEG-0.1f);
  uint32_t interrupted_ms = 100U+BODY_WEB_START_HOLD_MS;
  assert(BodyPd_Step(&c, BODY_PD_PD, interrupted_ms, pose, target, rate, &d));
  assert(d.mask == 0U && !c.start_pending);
  pose[0] = -2.5f;
  for (unsigned n = 0U; n < BODY_WEB_START_HOLD_MS/10U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, interrupted_ms+10U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U);
  }
  assert(BodyPd_Step(&c, BODY_PD_PD, interrupted_ms+10U+BODY_WEB_START_HOLD_MS, pose, target, rate, &d));
  assert(d.mask != 0U);
  assert(BodyPd_InitWeb(&c, 3.0f, 0.15f));
  pose[0] = 0.0f; rate[0] = 30.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 1000U, pose, target, rate, &d));
  rate[0] = 0.0f;
  for (unsigned n = 1U; n <= 30U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, 1000U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U); /* Filter tail alone must never arm correction. */
  }
}

static void test_web_small_angle_and_brief_lift(void)
{
  BodyPdContext c;
  BodyPdDecision d;
  float pose[2] = {0, 0}, target[2] = {0, 0}, rate[2] = {0, 0};
  assert(BODY_WEB_START_DEG == 0.40f && BODY_WEB_START_HOLD_MS == 250U);
  assert(BODY_WEB_STOP_DEG == 0.15f && BODY_WEB_RATE_HOLD_MS == 50U);
  assert(BodyPd_InitWeb(&c, BODY_WEB_DEFAULT_KP, BODY_WEB_DEFAULT_KD));
  assert(BodyPd_Step(&c, BODY_PD_PD, 100U, pose, target, rate, &d));
  /* A short 1.3-degree lift and a single gyro spike are not sustained tilts. */
  pose[1] = 1.3f; rate[1] = 30.0f;
  assert(BodyPd_Step(&c, BODY_PD_PD, 110U, pose, target, rate, &d));
  assert(d.mask == 0U);
  pose[1] = 0.0f; rate[1] = 0.0f;
  for (unsigned n = 0U; n < 100U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, 120U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U && !c.correction_active);
  }
  pose[1] = 1.2f; /* Reachable manual angle, one axis only. */
  for (unsigned n = 0U; n < 25U; ++n) {
    assert(BodyPd_Step(&c, BODY_PD_PD, 1120U+n*10U, pose, target, rate, &d));
    assert(d.mask == 0U);
  }
  assert(BodyPd_Step(&c, BODY_PD_PD, 1370U, pose, target, rate, &d));
  assert(c.correction_active && d.mask == 9U && d.signed_duty == -0.4f);
  assert(d.pulse_ms == BODY_WEB_MIN_PULSE_MS); /* Request floor, not measured motor rotation. */
  pose[1] = BODY_WEB_STOP_DEG;
  assert(BodyPd_Step(&c, BODY_PD_PD, 1380U, pose, target, rate, &d));
  assert(!c.correction_active && d.mask == 0U);
}

static void test_web_pulse_time_still_tracks_projected_pose_demand(void)
{
  const float rolls[] = {-0.4f, -0.68f, -2.5f};
  uint32_t lengths[3];
  for (unsigned i = 0U; i < 3U; ++i) {
    BodyPdContext c;
    BodyPdDecision d;
    float pose[2] = {rolls[i], 0}, target[2] = {0, 0}, rate[2] = {0, 0};
    assert(BodyPd_InitWeb(&c, BODY_WEB_DEFAULT_KP, BODY_WEB_DEFAULT_KD));
    for (uint32_t tick = 100U; tick <= 100U+BODY_WEB_START_HOLD_MS; tick += 10U)
      assert(BodyPd_Step(&c, BODY_PD_PD, tick, pose, target, rate, &d));
    assert(d.mask == 6U && d.signed_duty == 0.4f);
    lengths[i] = d.pulse_ms;
    assert(d.pulse_ms >= BODY_WEB_MIN_PULSE_MS && d.pulse_ms <= BODY_WEB_MAX_PULSE_MS);
  }
  assert(lengths[0] == BODY_WEB_MIN_PULSE_MS && lengths[2] == BODY_WEB_MAX_PULSE_MS);
  assert(lengths[0] < lengths[1] && lengths[1] < lengths[2]);
}

static void test_web_point_four_threshold_reaches_motor_request(void)
{
  for (unsigned axis = 0U; axis < 2U; ++axis) {
    for (int sign = -1; sign <= 1; sign += 2) {
      BodyPdContext c;
      BodyPdDecision d;
      float pose[2] = {0, 0}, target[2] = {0, 0}, rate[2] = {0, 0};
      pose[axis] = (float)sign*(BODY_WEB_START_DEG-0.01f);
      assert(BodyPd_InitWeb(&c, BODY_WEB_DEFAULT_KP, BODY_WEB_DEFAULT_KD));
      for (uint32_t tick = 100U; tick <= 500U; tick += 10U) {
        assert(BodyPd_Step(&c, BODY_PD_PD, tick, pose, target, rate, &d));
        assert(d.mask == 0U && !c.correction_active);
      }
      pose[axis] = (float)sign*BODY_WEB_START_DEG;
      for (uint32_t tick = 510U; tick < 510U+BODY_WEB_START_HOLD_MS; tick += 10U) {
        assert(BodyPd_Step(&c, BODY_PD_PD, tick, pose, target, rate, &d));
        assert(d.mask == 0U);
      }
      assert(BodyPd_Step(&c, BODY_PD_PD, 510U+BODY_WEB_START_HOLD_MS, pose, target, rate, &d));
      assert(c.correction_active && (d.mask == 6U || d.mask == 9U));
      assert(d.pulse_ms == BODY_WEB_MIN_PULSE_MS && fabsf(d.signed_duty) == 0.4f);
      pose[axis] = (float)sign*BODY_WEB_STOP_DEG;
      assert(BodyPd_Step(&c, BODY_PD_PD, 520U+BODY_WEB_START_HOLD_MS, pose, target, rate, &d));
      assert(!c.correction_active && d.mask == 0U);
    }
  }
}

int main(void)
{
  test_direction_and_damping();
  test_limits_and_clock();
  test_web_hysteresis_persistence_and_pulse();
  test_web_interrupted_trigger_and_single_rate_spike();
  test_web_small_angle_and_brief_lift();
  test_web_pulse_time_still_tracks_projected_pose_demand();
  test_web_point_four_threshold_reaches_motor_request();
  puts("body PD model tests passed (no hardware)");
  return 0;
}
