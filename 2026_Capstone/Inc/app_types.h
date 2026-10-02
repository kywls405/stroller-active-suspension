#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  MOTOR_FL = 0,
  MOTOR_FR,
  MOTOR_RL,
  MOTOR_RR,
  MOTOR_COUNT
} MotorId;

typedef enum
{
  APP_STATE_BOOT = 0,
  APP_STATE_INIT,
  APP_STATE_DISARMED,
  APP_STATE_ARMED,
  APP_STATE_FAULT
} AppState;

typedef enum
{
  CONTROL_MODE_MANUAL = 0,
  CONTROL_MODE_POSITION,
  CONTROL_MODE_IMU_DAMPING
} ControlMode;

#endif /* APP_TYPES_H */
