#include "pid.h"

#include <math.h>
#include <stddef.h>

static float PID_Clamp(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

void PID_Init(PIDController *pid,
              float kp,
              float ki,
              float kd,
              float output_min,
              float output_max,
              float integrator_min,
              float integrator_max)
{
  if (pid == NULL)
  {
    return;
  }

  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->output_min = output_min;
  pid->output_max = output_max;
  pid->integrator_min = integrator_min;
  pid->integrator_max = integrator_max;
  PID_Reset(pid);
}

void PID_Reset(PIDController *pid)
{
  if (pid == NULL)
  {
    return;
  }

  pid->integrator = 0.0f;
  pid->previous_error = 0.0f;
  pid->initialized = false;
}

bool PID_Update(PIDController *pid, float error, float dt_s, float *output)
{
  float derivative;
  float candidate_integrator;
  float unclamped;
  float clamped;

  if ((pid == NULL) || (output == NULL) ||
      !isfinite(error) || !isfinite(dt_s) ||
      (dt_s <= 0.0f) || (dt_s > 0.1f) ||
      !isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd) ||
      !isfinite(pid->integrator))
  {
    if (output != NULL)
    {
      *output = 0.0f;
    }
    return false;
  }

  derivative = pid->initialized ?
      ((error - pid->previous_error) / dt_s) : 0.0f;
  candidate_integrator = PID_Clamp(pid->integrator + (error * dt_s),
                                   pid->integrator_min,
                                   pid->integrator_max);
  unclamped = (pid->kp * error) +
              (pid->ki * candidate_integrator) +
              (pid->kd * derivative);
  if (!isfinite(unclamped))
  {
    *output = 0.0f;
    PID_Reset(pid);
    return false;
  }

  clamped = PID_Clamp(unclamped, pid->output_min, pid->output_max);

  /* Conditional integration anti-windup. */
  if ((unclamped == clamped) ||
      ((unclamped > pid->output_max) && (error < 0.0f)) ||
      ((unclamped < pid->output_min) && (error > 0.0f)))
  {
    pid->integrator = candidate_integrator;
  }

  pid->previous_error = error;
  pid->initialized = true;
  *output = clamped;
  return true;
}
