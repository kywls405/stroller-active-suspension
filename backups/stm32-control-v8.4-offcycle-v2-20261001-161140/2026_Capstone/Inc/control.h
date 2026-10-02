#ifndef CONTROL_H
#define CONTROL_H

#include "app_types.h"
#include "lsm6dso.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float accel_mps2[3];
  float gyro_rads[3];
  uint32_t timestamp_ms;
  bool valid;
} ControlImuInput;

void Control_Init(void);
void Control_Reset(void);
bool Control_SetMode(ControlMode mode);
ControlMode Control_GetMode(void);
bool Control_SetManualDuty(MotorId id, float duty);
float Control_GetManualDuty(MotorId id);
bool Control_SetPositionTarget(MotorId id, int64_t target_count);
int64_t Control_GetPositionTarget(MotorId id);
void Control_OnArm(void);
void Control_OnDisarm(void);
bool Control_Update(float dt_s, const ImuSample *imu_sample, bool armed);
bool Control_UpdateActive(float dt_s,
                          const ControlImuInput *chassis,
                          const ControlImuInput *seat,
                          bool armed);
uint32_t Control_GetLastCommandTick(void);

#endif /* CONTROL_H */
