#include "sd_logger.h"

#include "app_config.h"
#include "app_main.h"
#include "control.h"
#include "encoder.h"
#include "fatfs.h"
#include "fault.h"
#include "lsm6dso.h"
#include "main.h"
#include "motor.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
  uint32_t timestamp_ms;
  uint8_t app_state;
  uint8_t control_mode;
  uint16_t fault_code;
  float chassis_accel[3];
  float chassis_gyro[3];
  float motor_duty[MOTOR_COUNT];
  int32_t encoder_count[MOTOR_COUNT];
  float encoder_speed_cps[MOTOR_COUNT];
  int32_t motor_target[MOTOR_COUNT];
  int32_t position_error[MOTOR_COUNT];
  uint8_t motor_enabled[MOTOR_COUNT];
} SdLogRecord;

typedef struct
{
  uint8_t magic[8];
  uint16_t format_version;
  uint16_t record_size;
  uint32_t reserved;
} SdLogHeader;

_Static_assert(sizeof(SdLogRecord) == 116U, "Unexpected SD log record padding");
_Static_assert(sizeof(SdLogHeader) == 16U, "Unexpected SD log header padding");

static SdLogRecord log_buffer[SD_LOG_BUFFER_RECORDS];
static uint32_t buffered_count;
static uint32_t written_count;
static uint32_t dropped_count;
static uint32_t last_capture_tick;
static bool mounted;
static bool file_open;

static int32_t SDLogger_ClampInt64(int64_t value)
{
  if (value > INT32_MAX) { return INT32_MAX; }
  if (value < INT32_MIN) { return INT32_MIN; }
  return (int32_t)value;
}

static void SDLogger_Capture(void)
{
  SdLogRecord *record;
  const ImuSample *imu;
  uint32_t index;

  if (buffered_count >= SD_LOG_BUFFER_RECORDS)
  {
    if (dropped_count < UINT32_MAX) { ++dropped_count; }
    Fault_Set(FAULT_SD_LOG_OVERFLOW);
    return;
  }

  record = &log_buffer[buffered_count++];
  memset(record, 0, sizeof(*record));
  record->timestamp_ms = HAL_GetTick();
  record->app_state = (uint8_t)App_GetState();
  record->control_mode = (uint8_t)Control_GetMode();
  record->fault_code = (uint16_t)Fault_GetFlags();
  imu = LSM6DSO_GetLatest();
  if ((imu != NULL) && imu->valid)
  {
    memcpy(record->chassis_accel, imu->accel_mps2,
           sizeof(record->chassis_accel));
    memcpy(record->chassis_gyro, imu->gyro_rads,
           sizeof(record->chassis_gyro));
  }
  for (index = 0U; index < (uint32_t)MOTOR_COUNT; ++index)
  {
    const MotorState *motor = MotorDriver_GetState((MotorId)index);
    int64_t count = Encoder_GetRelativeCount((MotorId)index);
    int64_t target = Control_GetPositionTarget((MotorId)index);

    record->motor_duty[index] =
        (motor != NULL) ? motor->applied_command : 0.0f;
    record->encoder_count[index] = SDLogger_ClampInt64(count);
    record->encoder_speed_cps[index] =
        Encoder_GetSpeedCountsPerSecond((MotorId)index);
    record->motor_target[index] = SDLogger_ClampInt64(target);
    record->position_error[index] = SDLogger_ClampInt64(target - count);
    record->motor_enabled[index] =
        MotorDriver_IsEnabled((MotorId)index) ? 1U : 0U;
  }
}

bool SDLogger_Init(void)
{
  char path[24];
  FRESULT result;
  FSIZE_t existing_size;

  if (mounted && file_open)
  {
    return true;
  }
  buffered_count = 0U;
  written_count = 0U;
  dropped_count = 0U;
  last_capture_tick = HAL_GetTick();
  mounted = false;
  file_open = false;

  if (retSD != 0U)
  {
    Fault_Set(FAULT_SD_INIT_ERROR);
    return false;
  }
  result = f_mount(&SDFatFS, SDPath, 1U);
  if (result != FR_OK)
  {
    Fault_Set(FAULT_SD_INIT_ERROR);
    return false;
  }
  mounted = true;
  (void)snprintf(path, sizeof(path), "%sstroller.bin", SDPath);
  result = f_open(&SDFile, path, FA_OPEN_ALWAYS | FA_WRITE);
  if (result != FR_OK)
  {
    Fault_Set(FAULT_SD_INIT_ERROR);
    mounted = false;
    return false;
  }
  file_open = true;
  existing_size = f_size(&SDFile);
  if (existing_size == 0U)
  {
    const SdLogHeader header =
    {
      { 'S', 'T', 'R', 'L', 'O', 'G', '0', '1' },
      1U,
      (uint16_t)sizeof(SdLogRecord),
      0U
    };
    UINT bytes_written = 0U;
    result = f_write(&SDFile, &header, sizeof(header), &bytes_written);
    if ((result != FR_OK) || (bytes_written != sizeof(header)))
    {
      Fault_Set(FAULT_SD_WRITE_ERROR);
      (void)f_close(&SDFile);
      file_open = false;
      mounted = false;
      return false;
    }
  }
  else if (f_lseek(&SDFile, existing_size) != FR_OK)
  {
    Fault_Set(FAULT_SD_WRITE_ERROR);
    (void)f_close(&SDFile);
    file_open = false;
    mounted = false;
    return false;
  }
  (void)f_sync(&SDFile);
  Fault_Clear(FAULT_SD_INIT_ERROR);
  return true;
}

void SDLogger_Task(bool armed)
{
  uint32_t now = HAL_GetTick();

  if (!mounted || !file_open)
  {
    return;
  }
  if (armed)
  {
    if ((now - last_capture_tick) >= SD_LOG_CAPTURE_PERIOD_MS)
    {
      last_capture_tick = now;
      SDLogger_Capture();
    }
  }
  else if (buffered_count > 0U)
  {
    (void)SDLogger_Flush();
  }
}

bool SDLogger_Flush(void)
{
  FRESULT result;
  UINT bytes_written = 0U;
  UINT byte_count;

  if (!mounted || !file_open)
  {
    return false;
  }
  if (App_GetState() == APP_STATE_ARMED)
  {
    return false;
  }
  if (buffered_count == 0U)
  {
    return true;
  }

  byte_count = (UINT)(buffered_count * sizeof(SdLogRecord));
  result = f_write(&SDFile, log_buffer, byte_count, &bytes_written);
  if ((result != FR_OK) || (bytes_written != byte_count) ||
      (f_sync(&SDFile) != FR_OK))
  {
    Fault_Set(FAULT_SD_WRITE_ERROR);
    return false;
  }
  written_count += buffered_count;
  buffered_count = 0U;
  Fault_Clear(FAULT_SD_WRITE_ERROR);
  Fault_Clear(FAULT_SD_LOG_OVERFLOW);
  return true;
}

bool SDLogger_IsMounted(void) { return mounted && file_open; }
uint32_t SDLogger_GetBufferedCount(void) { return buffered_count; }
uint32_t SDLogger_GetWrittenCount(void) { return written_count; }
uint32_t SDLogger_GetDroppedCount(void) { return dropped_count; }
