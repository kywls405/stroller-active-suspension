#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "app_types.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t enabled, stopped, step, cycles, pulses, stop_reason, reset_status;
} MotorCycleSnapshot;
extern volatile MotorCycleSnapshot g_motor_cycle;

void App_Init(void);
void App_SetResetStatus(uint32_t reset_status);
void App_PrintMotorCycleStatus(void);
void App_Task(void);
void App_RunOnce(void);
void App_OnControlTimerElapsed(void);
AppState App_GetState(void);
bool App_Arm(void);
void App_Disarm(void);
void App_EmergencyStop(void);
bool App_ClearFault(void);
void App_ConfirmEncoderZero(void);
bool App_IsEncoderZeroConfirmed(void);
uint32_t App_GetControlOverrunCount(void);
uint32_t App_GetLastControlIntervalUs(void);

#endif /* APP_MAIN_H */
