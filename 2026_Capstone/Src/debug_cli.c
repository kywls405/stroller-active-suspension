#include "debug_cli.h"

#include "app_config.h"
#include "app_main.h"
#include "commissioning.h"
#include "control.h"
#include "debug_log.h"
#include "encoder.h"
#include "fault.h"
#include "motor.h"
#include "mpu6050.h"
#include "sd_logger.h"
#include "tim.h"
#include "uno_uart.h"
#include "usart.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static uint8_t rx_ring[DEBUG_CLI_RX_BUFFER_SIZE];
static uint8_t rx_interrupt_byte;
static char command_line[DEBUG_CLI_LINE_SIZE];
static uint16_t command_length;
static bool discard_line;
#if MOTOR_STANDALONE_CYCLE_MODE == 0
static const char * const motor_names[MOTOR_COUNT] =
{
  "FL", "FR", "RL", "RR"
};

static bool DebugCLI_MotorFromName(const char *name, MotorId *id)
{
  if ((name == NULL) || (id == NULL))
  {
    return false;
  }
  if (strcmp(name, "fl") == 0) { *id = MOTOR_FL; return true; }
  if (strcmp(name, "fr") == 0) { *id = MOTOR_FR; return true; }
  if (strcmp(name, "rl") == 0) { *id = MOTOR_RL; return true; }
  if (strcmp(name, "rr") == 0) { *id = MOTOR_RR; return true; }
  return false;
}

static bool DebugCLI_ParseFloat(const char *text, float *value)
{
  char *end;

  if ((text == NULL) || (value == NULL))
  {
    return false;
  }
  errno = 0;
  *value = strtof(text, &end);
  return (errno == 0) && (end != text) && (*end == '\0');
}

static bool DebugCLI_ParseInt64(const char *text, int64_t *value)
{
  char *end;
  long long parsed;

  if ((text == NULL) || (value == NULL))
  {
    return false;
  }
  errno = 0;
  parsed = strtoll(text, &end, 10);
  if ((errno != 0) || (end == text) || (*end != '\0'))
  {
    return false;
  }
  *value = (int64_t)parsed;
  return true;
}

static void DebugCLI_PrintHelp(void)
{
  DebugLog_Write("help | status | arm | disarm | estop\r\n");
  DebugLog_Write("fault | fault clear | encoder | encoder zero | imu\r\n");
  DebugLog_Write("sd status | sd mount | sd flush\r\n");
  DebugLog_Write("motor <fl|fr|rl|rr> <duty> | motor stop\r\n");
  DebugLog_Write("mode <manual|position|imu> | target <fl|fr|rl|rr> <count>\r\n");
  if (COMMISSIONING_MODE != 0) { DebugLog_Write("diag help : commissioning capture and bounded motor tests\r\n"); }
}

static void DebugCLI_PrintStatus(void)
{
  uint32_t index;

  DebugLog_Printf("state=%u mode=%u faults=0x%08lX last=0x%08lX\r\n",
                  (unsigned int)App_GetState(),
                  (unsigned int)Control_GetMode(),
                  (unsigned long)Fault_GetFlags(),
                  (unsigned long)Fault_GetLast());
  DebugLog_Printf("pwm: T1=%lu/%lu T8=%lu/%lu T10=%lu/%lu T11=%lu/%lu\r\n",
                  (unsigned long)htim1.Init.Prescaler,
                  (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim1),
                  (unsigned long)htim8.Init.Prescaler,
                  (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim8),
                  (unsigned long)htim10.Init.Prescaler,
                  (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim10),
                  (unsigned long)htim11.Init.Prescaler,
                  (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim11));
  DebugLog_Printf("mpu6050=0x%02X ready=%u uno=%u tx=%lu drops=%lu rx_control=%lu rx_crc=%lu\r\n",
                  (unsigned int)MPU6050_GetWhoAmI(),
                  MPU6050_IsInitialized() ? 1U : 0U,
                  UNO_UART_IsReady() ? 1U : 0U,
                  (unsigned long)UNO_UART_GetSentFrameCount(),
                  (unsigned long)UNO_UART_GetDropCount(),
                  (unsigned long)UNO_UART_GetReceivedPingCount(),
                  (unsigned long)UNO_UART_GetRxCrcErrorCount());
  DebugLog_Printf("sd=%u buffered=%lu written=%lu dropped=%lu\r\n",
                  SDLogger_IsMounted() ? 1U : 0U,
                  (unsigned long)SDLogger_GetBufferedCount(),
                  (unsigned long)SDLogger_GetWrittenCount(),
                  (unsigned long)SDLogger_GetDroppedCount());
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorState *motor = MotorDriver_GetState((MotorId)index);
    bool channel_a_high = false;
    bool channel_b_high = false;
    (void)Encoder_GetInputLevels((MotorId)index,
                                 &channel_a_high,
                                 &channel_b_high);
    DebugLog_Printf("%s(m%lu) AB=%u%u raw=%lu rel=%ld d=%ld cps=%ld en=%u pwm=%lu/%lu\r\n",
                    motor_names[index],
                    (unsigned long)index,
                    channel_a_high ? 1U : 0U,
                    channel_b_high ? 1U : 0U,
                    (unsigned long)Encoder_GetRawCount((MotorId)index),
                    (long)Encoder_GetRelativeCount((MotorId)index),
                    (long)Encoder_GetDelta((MotorId)index),
                    (long)Encoder_GetSpeedCountsPerSecond((MotorId)index),
                    motor != NULL ? (motor->enabled ? 1U : 0U) : 0U,
                    motor != NULL ? (unsigned long)motor->rpwm_compare : 0UL,
                    motor != NULL ? (unsigned long)motor->lpwm_compare : 0UL);
  }
}

static void DebugCLI_PrintEncoders(void)
{
  uint32_t index;
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    bool channel_a_high = false;
    bool channel_b_high = false;
    (void)Encoder_GetInputLevels((MotorId)index,
                                 &channel_a_high,
                                 &channel_b_high);
    DebugLog_Printf("%s(m%lu) AB=%u%u raw=%lu rel=%ld delta=%ld cps=%ld\r\n",
                    motor_names[index],
                    (unsigned long)index,
                    channel_a_high ? 1U : 0U,
                    channel_b_high ? 1U : 0U,
                    (unsigned long)Encoder_GetRawCount((MotorId)index),
                    (long)Encoder_GetRelativeCount((MotorId)index),
                    (long)Encoder_GetDelta((MotorId)index),
                    (long)Encoder_GetSpeedCountsPerSecond((MotorId)index));
  }
}

static void DebugCLI_PrintImu(void)
{
  const Mpu6050Sample *sample = MPU6050_GetLatest();
  if ((sample == NULL) || !sample->valid)
  {
    DebugLog_Printf("mpu6050 invalid who=0x%02X\r\n",
                    (unsigned int)MPU6050_GetWhoAmI());
    return;
  }
  DebugLog_Printf("mpu6050 A_mg=%ld,%ld,%ld G_mdps=%ld,%ld,%ld age=%lu\r\n",
                  (long)sample->accel_mg[0],
                  (long)sample->accel_mg[1],
                  (long)sample->accel_mg[2],
                  (long)sample->gyro_mdps[0],
                  (long)sample->gyro_mdps[1],
                  (long)sample->gyro_mdps[2],
                  (unsigned long)(HAL_GetTick() - sample->timestamp_ms));
}
#endif /* Legacy diagnostic/control helpers are not part of motor-only mode. */

static void DebugCLI_ProcessLine(char *line)
{
  char *command = strtok(line, " \t");
  char *arg1;
  char *arg2;
  char *arg3;
  char *arg4;

  if (command == NULL)
  {
    return;
  }
  arg1 = strtok(NULL, " \t");
  arg2 = strtok(NULL, " \t");
  arg3 = strtok(NULL, " \t");
  arg4 = strtok(NULL, " \t");

#if MOTOR_STANDALONE_CYCLE_MODE != 0
  (void)arg3; (void)arg4;
  /* This build is not active suspension. Do not allow legacy manual/PD/SD
   * commands to change or block the autonomous motor owner. Stop is latched. */
  if (strcmp(command, "estop") == 0) { App_EmergencyStop(); }
  else if (strcmp(command, "stop") == 0 || strcmp(command, "disarm") == 0 ||
      (strcmp(command, "motor") == 0 && arg1 != NULL && strcmp(arg1, "stop") == 0) ||
      (strcmp(command, "diag") == 0 && arg1 != NULL &&
       (strcmp(arg1, "stop") == 0 || (strcmp(arg1, "offcycle") == 0 && arg2 != NULL && strcmp(arg2, "stop") == 0)))) {
    App_Disarm(); DebugLog_Write("OK cycle stopped; restart required\r\n");
  } else if (strcmp(command, "status") == 0 || strcmp(command, "fault") == 0 ||
      (strcmp(command, "diag") == 0 && arg1 != NULL &&
       (strcmp(arg1, "status") == 0 || strcmp(arg1, "web") == 0 || strcmp(arg1, "offcycle") == 0))) {
    App_PrintMotorCycleStatus();
  } else if (strcmp(command, "help") == 0) {
    DebugLog_Write("MOTOR ONLY AUTO: status | stop | disarm | estop | diag stop. Web ON/OFF ignored; no re-arm command.\r\n");
  } else {
    DebugLog_Write("ERR motor-only profile: command disabled; status/stop/estop only\r\n");
  }
  return;
#else

  if (strcmp(command, "diag") == 0)
  {
    if (!Commissioning_HandleCommand(arg1, arg2, arg3, arg4))
    {
      DebugLog_Write("ERR commissioning mode is disabled\r\n");
    }
    return;
  }

  if (strcmp(command, "help") == 0)
  {
    DebugCLI_PrintHelp();
  }
  else if (strcmp(command, "status") == 0)
  {
    DebugCLI_PrintStatus();
  }
  else if (strcmp(command, "arm") == 0)
  {
    DebugLog_Write(App_Arm() ? "OK armed\r\n" : "ERR arm rejected\r\n");
  }
  else if (strcmp(command, "disarm") == 0)
  {
    App_Disarm();
    DebugLog_Write("OK disarmed\r\n");
  }
  else if (strcmp(command, "estop") == 0)
  {
    App_EmergencyStop();
    DebugLog_Write("FAULT emergency stop\r\n");
  }
  else if (strcmp(command, "fault") == 0)
  {
    if ((arg1 != NULL) && (strcmp(arg1, "clear") == 0))
    {
      DebugLog_Write(App_ClearFault() ? "OK fault cleared\r\n" :
                                           "ERR fault persists\r\n");
    }
    else
    {
      DebugLog_Printf("faults=0x%08lX last=0x%08lX\r\n",
                      (unsigned long)Fault_GetFlags(),
                      (unsigned long)Fault_GetLast());
    }
  }
  else if (strcmp(command, "encoder") == 0)
  {
    if ((arg1 != NULL) && (strcmp(arg1, "zero") == 0))
    {
      if ((App_GetState() == APP_STATE_DISARMED) &&
          ((COMMISSIONING_MODE == 0) || !Commissioning_IsBusy()))
      {
        Encoder_ZeroAll();
        App_ConfirmEncoderZero();
        DebugLog_Write("OK encoders zeroed\r\n");
      }
      else
      {
        DebugLog_Write("ERR disarm/diag stop first\r\n");
      }
    }
    else
    {
      DebugCLI_PrintEncoders();
    }
  }
  else if (strcmp(command, "imu") == 0)
  {
    if ((arg1 != NULL) && (strcmp(arg1, "calibrate") == 0))
    {
      if (!Commissioning_HandleCommand("imu", "calibrate", NULL, NULL))
      {
        DebugLog_Write("ERR calibration requires IMU shadow commissioning mode\r\n");
      }
    }
    else
    {
      DebugCLI_PrintImu();
    }
  }
  else if (strcmp(command, "sd") == 0)
  {
    if ((arg1 == NULL) || (strcmp(arg1, "status") == 0))
    {
      DebugLog_Printf("sd=%u buffered=%lu written=%lu dropped=%lu\r\n",
                      SDLogger_IsMounted() ? 1U : 0U,
                      (unsigned long)SDLogger_GetBufferedCount(),
                      (unsigned long)SDLogger_GetWrittenCount(),
                      (unsigned long)SDLogger_GetDroppedCount());
    }
    else if ((App_GetState() != APP_STATE_DISARMED) ||
             ((COMMISSIONING_MODE != 0) && Commissioning_IsBusy()))
    {
      DebugLog_Write("ERR disarm first\r\n");
    }
    else if (strcmp(arg1, "mount") == 0)
    {
      DebugLog_Write(SDLogger_Init() ? "OK sd mounted\r\n" :
                                       "ERR sd mount\r\n");
    }
    else if (strcmp(arg1, "flush") == 0)
    {
      DebugLog_Write(SDLogger_Flush() ? "OK sd flushed\r\n" :
                                        "ERR sd flush\r\n");
    }
    else
    {
      DebugLog_Write("ERR usage: sd <status|mount|flush>\r\n");
    }
  }
  else if (strcmp(command, "motor") == 0)
  {
    if ((arg1 != NULL) && (strcmp(arg1, "stop") == 0))
    {
      if (COMMISSIONING_MODE != 0) { Commissioning_Stop(); }
      MotorDriver_StopAll();
      DebugLog_Write("OK motors stopped\r\n");
    }
    else
    {
      MotorId id;
      float duty;
      if ((COMMISSIONING_MODE != 0) || (App_GetState() != APP_STATE_ARMED) ||
          (Control_GetMode() != CONTROL_MODE_MANUAL))
      {
        DebugLog_Write("ERR requires armed manual mode\r\n");
      }
      else if (!DebugCLI_MotorFromName(arg1, &id) ||
               !DebugCLI_ParseFloat(arg2, &duty))
      {
        DebugLog_Write("ERR usage: motor <fl|fr|rl|rr> <duty>\r\n");
      }
      else
      {
        (void)Control_SetManualDuty(id, duty);
        DebugLog_Write("OK\r\n");
      }
    }
  }
  else if (strcmp(command, "mode") == 0)
  {
    ControlMode mode;
    bool valid = true;

    if (arg1 == NULL) { valid = false; mode = CONTROL_MODE_MANUAL; }
    else if (strcmp(arg1, "manual") == 0) { mode = CONTROL_MODE_MANUAL; }
    else if (strcmp(arg1, "position") == 0) { mode = CONTROL_MODE_POSITION; }
    else if (strcmp(arg1, "imu") == 0) { mode = CONTROL_MODE_IMU_DAMPING; }
    else { valid = false; mode = CONTROL_MODE_MANUAL; }

    if ((App_GetState() != APP_STATE_DISARMED) ||
        ((COMMISSIONING_MODE != 0) && Commissioning_IsBusy()))
    {
      DebugLog_Write("ERR disarm before mode change\r\n");
    }
    else if (!valid || !Control_SetMode(mode))
    {
      DebugLog_Write("ERR mode\r\n");
    }
    else
    {
      DebugLog_Write("OK mode set\r\n");
    }
  }
  else if (strcmp(command, "target") == 0)
  {
    MotorId id;
    int64_t target;
    if ((App_GetState() != APP_STATE_ARMED) ||
        (Control_GetMode() != CONTROL_MODE_POSITION))
    {
      DebugLog_Write("ERR requires armed position mode\r\n");
    }
    else if (!DebugCLI_MotorFromName(arg1, &id) ||
             !DebugCLI_ParseInt64(arg2, &target))
    {
      DebugLog_Write("ERR usage: target <fl|fr|rl|rr> <count>\r\n");
    }
    else
    {
      (void)Control_SetPositionTarget(id, target);
      DebugLog_Write("OK\r\n");
    }
  }
  else
  {
    DebugLog_Write("ERR unknown command\r\n");
  }
#endif /* MOTOR_STANDALONE_CYCLE_MODE */
}

bool DebugCLI_Init(void)
{
  rx_head = 0U;
  rx_tail = 0U;
  command_length = 0U;
  discard_line = false;
  if (HAL_UART_Receive_IT(&huart3, &rx_interrupt_byte, 1U) != HAL_OK)
  {
    Fault_Set(FAULT_DEBUG_UART_ERROR);
    return false;
  }
  return true;
}

void DebugCLI_Task(void)
{
  while (rx_tail != rx_head)
  {
    char byte = (char)rx_ring[rx_tail];
    uint16_t next = (uint16_t)(rx_tail + 1U);
    if (next >= DEBUG_CLI_RX_BUFFER_SIZE) { next = 0U; }
    rx_tail = next;

    if ((byte == '\r') || (byte == '\n'))
    {
      if (!discard_line && (command_length > 0U))
      {
        command_line[command_length] = '\0';
        DebugCLI_ProcessLine(command_line);
      }
      command_length = 0U;
      discard_line = false;
    }
    else if (!discard_line)
    {
      if (command_length < (DEBUG_CLI_LINE_SIZE - 1U))
      {
        command_line[command_length++] = byte;
      }
      else
      {
        command_length = 0U;
        discard_line = true;
        Fault_Set(FAULT_DEBUG_RX_OVERFLOW);
      }
    }
  }
}

void DebugCLI_OnRxComplete(void)
{
  uint16_t next = (uint16_t)(rx_head + 1U);
  if (next >= DEBUG_CLI_RX_BUFFER_SIZE) { next = 0U; }
  if (next == rx_tail)
  {
    Fault_Set(FAULT_DEBUG_RX_OVERFLOW);
  }
  else
  {
    rx_ring[rx_head] = rx_interrupt_byte;
    rx_head = next;
  }
  if (HAL_UART_Receive_IT(&huart3, &rx_interrupt_byte, 1U) != HAL_OK)
  {
    Fault_Set(FAULT_DEBUG_UART_ERROR);
  }
}

void DebugCLI_OnError(void)
{
  Fault_Set(FAULT_DEBUG_UART_ERROR);
  (void)HAL_UART_Receive_IT(&huart3, &rx_interrupt_byte, 1U);
}
