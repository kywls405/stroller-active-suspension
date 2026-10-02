#include "lsm6dso.h"

#include "app_config.h"
#include "fault.h"
#include "main.h"
#include "motor.h"
#include "spi.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#define LSM6DSO_REG_INT1_CTRL       0x0DU
#define LSM6DSO_REG_WHO_AM_I        0x0FU
#define LSM6DSO_REG_CTRL1_XL        0x10U
#define LSM6DSO_REG_CTRL2_G         0x11U
#define LSM6DSO_REG_CTRL3_C         0x12U
#define LSM6DSO_REG_OUTX_L_G        0x22U

#define LSM6DSO_WHO_AM_I_VALUE      0x6CU
#define LSM6DSO_SPI_READ_BIT        0x80U
#define LSM6DSO_CTRL3_SW_RESET      0x01U
#define LSM6DSO_CTRL3_BDU_IF_INC    0x44U

#define STANDARD_GRAVITY_MPS2       9.80665f
#define DEGREES_TO_RADIANS          0.01745329251994329577f

static volatile uint32_t imu_data_ready_pending;
static ImuSample latest_sample;
static uint8_t who_am_i;
static bool imu_initialized;
static float gyro_bias_rads[3];

static const uint8_t accel_axis_map[3] =
{
  IMU_ACCEL_MAP_X, IMU_ACCEL_MAP_Y, IMU_ACCEL_MAP_Z
};
static const int8_t accel_axis_sign[3] =
{
  IMU_ACCEL_SIGN_X, IMU_ACCEL_SIGN_Y, IMU_ACCEL_SIGN_Z
};
static const uint8_t gyro_axis_map[3] =
{
  IMU_GYRO_MAP_X, IMU_GYRO_MAP_Y, IMU_GYRO_MAP_Z
};
static const int8_t gyro_axis_sign[3] =
{
  IMU_GYRO_SIGN_X, IMU_GYRO_SIGN_Y, IMU_GYRO_SIGN_Z
};

static void LSM6DSO_Select(void)
{
  HAL_GPIO_WritePin(LSM6DSO_CS_GPIO_Port, LSM6DSO_CS_Pin, GPIO_PIN_RESET);
}

static void LSM6DSO_Deselect(void)
{
  HAL_GPIO_WritePin(LSM6DSO_CS_GPIO_Port, LSM6DSO_CS_Pin, GPIO_PIN_SET);
}

static bool LSM6DSO_ReadRegisters(uint8_t address,
                                  uint8_t *data,
                                  uint16_t length)
{
  HAL_StatusTypeDef status;
  uint8_t command = address | LSM6DSO_SPI_READ_BIT;

  if ((data == NULL) || (length == 0U))
  {
    return false;
  }

  LSM6DSO_Select();
  status = HAL_SPI_Transmit(&hspi1, &command, 1U, LSM6DSO_SPI_TIMEOUT_MS);
  if (status == HAL_OK)
  {
    status = HAL_SPI_Receive(&hspi1, data, length, LSM6DSO_SPI_TIMEOUT_MS);
  }
  LSM6DSO_Deselect();
  if (status != HAL_OK)
  {
    Fault_Set(FAULT_IMU_SPI_ERROR);
    return false;
  }
  return true;
}

static bool LSM6DSO_WriteRegister(uint8_t address, uint8_t value)
{
  HAL_StatusTypeDef status;
  uint8_t frame[2];

  frame[0] = address & (uint8_t)~LSM6DSO_SPI_READ_BIT;
  frame[1] = value;
  LSM6DSO_Select();
  status = HAL_SPI_Transmit(&hspi1, frame, sizeof(frame),
                            LSM6DSO_SPI_TIMEOUT_MS);
  LSM6DSO_Deselect();
  if (status != HAL_OK)
  {
    Fault_Set(FAULT_IMU_SPI_ERROR);
    return false;
  }
  return true;
}

static bool LSM6DSO_Reset(void)
{
  uint32_t start_tick;
  uint8_t ctrl3 = LSM6DSO_CTRL3_SW_RESET;

  if (!LSM6DSO_WriteRegister(LSM6DSO_REG_CTRL3_C, LSM6DSO_CTRL3_SW_RESET))
  {
    return false;
  }
  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < LSM6DSO_RESET_TIMEOUT_MS)
  {
    if (!LSM6DSO_ReadRegisters(LSM6DSO_REG_CTRL3_C, &ctrl3, 1U))
    {
      return false;
    }
    if ((ctrl3 & LSM6DSO_CTRL3_SW_RESET) == 0U)
    {
      return true;
    }
    HAL_Delay(1U);
  }
  Fault_Set(FAULT_IMU_INIT_FAILED);
  return false;
}

static void LSM6DSO_ConsumeDataReady(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  if (imu_data_ready_pending > 0U)
  {
    --imu_data_ready_pending;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
}

bool LSM6DSO_Init(void)
{
  memset(&latest_sample, 0, sizeof(latest_sample));
  memset(gyro_bias_rads, 0, sizeof(gyro_bias_rads));
  imu_data_ready_pending = 0U;
  who_am_i = 0U;
  imu_initialized = false;
  LSM6DSO_Deselect();

  if (!LSM6DSO_CheckWhoAmI() || !LSM6DSO_Reset() ||
      !LSM6DSO_WriteRegister(LSM6DSO_REG_CTRL3_C,
                             LSM6DSO_CTRL3_BDU_IF_INC) ||
      !LSM6DSO_WriteRegister(LSM6DSO_REG_CTRL1_XL,
                             LSM6DSO_CTRL1_XL_VALUE) ||
      !LSM6DSO_WriteRegister(LSM6DSO_REG_CTRL2_G,
                             LSM6DSO_CTRL2_G_VALUE) ||
      !LSM6DSO_WriteRegister(LSM6DSO_REG_INT1_CTRL,
                             LSM6DSO_INT1_CTRL_VALUE))
  {
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  imu_initialized = true;
  return true;
}

uint8_t LSM6DSO_ReadWhoAmI(void)
{
  (void)LSM6DSO_CheckWhoAmI();
  return who_am_i;
}

bool LSM6DSO_CheckWhoAmI(void)
{
  if (!LSM6DSO_ReadRegisters(LSM6DSO_REG_WHO_AM_I, &who_am_i, 1U))
  {
    return false;
  }
  return who_am_i == LSM6DSO_WHO_AM_I_VALUE;
}

uint8_t LSM6DSO_GetWhoAmI(void)
{
  return who_am_i;
}

bool LSM6DSO_ReadRaw(int16_t accel_raw[3], int16_t gyro_raw[3])
{
  uint8_t data[12];
  uint32_t axis;

  if (!imu_initialized || (accel_raw == NULL) || (gyro_raw == NULL) ||
      !LSM6DSO_ReadRegisters(LSM6DSO_REG_OUTX_L_G, data, sizeof(data)))
  {
    return false;
  }
  for (axis = 0U; axis < 3U; ++axis)
  {
    uint32_t gyro_offset = axis * 2U;
    uint32_t accel_offset = gyro_offset + 6U;
    gyro_raw[axis] = (int16_t)(((uint16_t)data[gyro_offset + 1U] << 8U) |
                               (uint16_t)data[gyro_offset]);
    accel_raw[axis] = (int16_t)(((uint16_t)data[accel_offset + 1U] << 8U) |
                                (uint16_t)data[accel_offset]);
  }
  return true;
}

bool LSM6DSO_ReadScaled(ImuSample *sample)
{
  float accel_scale = LSM6DSO_ACCEL_MG_PER_LSB *
                      0.001f * STANDARD_GRAVITY_MPS2;
  float gyro_scale = LSM6DSO_GYRO_MDPS_PER_LSB *
                     0.001f * DEGREES_TO_RADIANS;
  uint32_t axis;

  if (sample == NULL)
  {
    return false;
  }
  sample->valid = false;
  if (!LSM6DSO_ReadRaw(sample->accel_raw, sample->gyro_raw))
  {
    return false;
  }

  for (axis = 0U; axis < 3U; ++axis)
  {
    uint8_t accel_source = accel_axis_map[axis];
    uint8_t gyro_source = gyro_axis_map[axis];
    if ((accel_source > 2U) || (gyro_source > 2U))
    {
      Fault_Set(FAULT_INTERNAL_STATE);
      return false;
    }
    sample->accel_mps2[axis] =
        (float)sample->accel_raw[accel_source] * accel_scale *
        (float)accel_axis_sign[axis];
    sample->gyro_rads[axis] =
        ((float)sample->gyro_raw[gyro_source] * gyro_scale *
         (float)gyro_axis_sign[axis]) - gyro_bias_rads[axis];
  }
  sample->timestamp_ms = HAL_GetTick();
  sample->valid = true;
  latest_sample = *sample;
  LSM6DSO_ConsumeDataReady();
  return true;
}

bool LSM6DSO_ReadSample(ImuSample *sample)
{
  return LSM6DSO_ReadScaled(sample);
}

void LSM6DSO_OnDataReady(void)
{
  if (imu_data_ready_pending < UINT32_MAX)
  {
    ++imu_data_ready_pending;
  }
}

bool LSM6DSO_IsDataReady(void)
{
  return imu_initialized && (imu_data_ready_pending > 0U);
}

bool LSM6DSO_CalibrateGyro(void)
{
  float accumulated[3] = { 0.0f, 0.0f, 0.0f };
  float gyro_scale = LSM6DSO_GYRO_MDPS_PER_LSB *
                     0.001f * DEGREES_TO_RADIANS;
  uint32_t sample_index;
  uint32_t axis;

  if (!imu_initialized || (LSM6DSO_GYRO_CALIBRATION_SAMPLES == 0U))
  {
    return false;
  }
  MotorDriver_DisableAll();
  for (sample_index = 0U;
       sample_index < LSM6DSO_GYRO_CALIBRATION_SAMPLES;
       ++sample_index)
  {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];

    if (!LSM6DSO_ReadRaw(accel_raw, gyro_raw))
    {
      return false;
    }
    for (axis = 0U; axis < 3U; ++axis)
    {
      uint8_t source = gyro_axis_map[axis];
      if (source > 2U)
      {
        Fault_Set(FAULT_INTERNAL_STATE);
        return false;
      }
      accumulated[axis] += (float)gyro_raw[source] * gyro_scale *
                           (float)gyro_axis_sign[axis];
    }
    HAL_Delay(LSM6DSO_GYRO_CALIBRATION_PERIOD_MS);
  }
  for (axis = 0U; axis < 3U; ++axis)
  {
    gyro_bias_rads[axis] = accumulated[axis] /
        (float)LSM6DSO_GYRO_CALIBRATION_SAMPLES;
  }
  return true;
}

const ImuSample *LSM6DSO_GetLatest(void)
{
  return &latest_sample;
}

const ImuSample *LSM6DSO_GetLatestSample(void)
{
  return LSM6DSO_GetLatest();
}

bool LSM6DSO_IsInitialized(void)
{
  return imu_initialized;
}
