#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct
{
  float kp;
  float ki;
  float kd;
  float integrator;
  float previous_error;
  float output_min;
  float output_max;
  float integrator_min;
  float integrator_max;
  bool initialized;
} PIDController;

void PID_Init(PIDController *pid,
              float kp,
              float ki,
              float kd,
              float output_min,
              float output_max,
              float integrator_min,
              float integrator_max);
void PID_Reset(PIDController *pid);
bool PID_Update(PIDController *pid, float error, float dt_s, float *output);

#endif /* PID_H */
