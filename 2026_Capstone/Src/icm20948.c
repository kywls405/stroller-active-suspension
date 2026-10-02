/*
 * GY-521 MPU6050 driver.
 *
 * The filename is retained so existing STM32CubeIDE generated build files keep
 * compiling the IMU source.  The public API and implementation are MPU6050.
 * PA5 and PA7 are configured as software-I2C SCL and SDA respectively.
 */
#include "mpu6050.h"

#include "app_config.h"
#include "debug_log.h"
#include "fault.h"
#include "main.h"

#include <stddef.h>
#include <string.h>

#define MPU6050_I2C_ADDRESS                 0x68U

#define MPU6050_REG_SMPLRT_DIV              0x19U
#define MPU6050_REG_CONFIG                  0x1AU
#define MPU6050_REG_GYRO_CONFIG             0x1BU
#define MPU6050_REG_ACCEL_CONFIG            0x1CU
#define MPU6050_REG_ACCEL_CONFIG_2          0x1DU
#define MPU6050_REG_INT_ENABLE              0x38U
#define MPU6050_REG_ACCEL_XOUT_H            0x3BU
#define MPU6050_REG_PWR_MGMT_1              0x6BU
#define MPU6050_REG_PWR_MGMT_2              0x6CU
#define MPU6050_REG_WHO_AM_I                0x75U

#define MPU6050_WHO_AM_I_VALUE              0x68U
#define MPU6050_DEVICE_RESET                0x80U
#define MPU6050_CLOCK_PLL_X_GYRO            0x01U

/* DLPF about 44 Hz, accel +/-4 g, gyro +/-500 dps, 100 Hz output. */
#define MPU6050_CONFIG_VALUE                0x03U
#define MPU6050_GYRO_CONFIG_VALUE           0x08U
#define MPU6050_ACCEL_CONFIG_VALUE          0x08U
#define MPU6050_ACCEL_CONFIG_2_VALUE        0x03U
#define MPU6050_SAMPLE_RATE_DIV             9U

#define MPU6050_ACCEL_LSB_PER_G             8192L
#define MPU6050_GYRO_SCALE_NUMERATOR        2000L
#define MPU6050_GYRO_SCALE_DENOMINATOR      131L
#define MPU6050_TEMP_OFFSET_CDEG            3653L
#define MPU6050_TEMP_SCALE_NUMERATOR        100L
#define MPU6050_TEMP_SCALE_DENOMINATOR      340L

#define MPU6050_I2C_HALF_PERIOD_US          5U
#define MPU6050_SCL_RELEASE_TIMEOUT_US      1000U

static bool initialized;
static uint8_t who_am_i;
static Mpu6050Sample latest_sample;

static void MPU6050_DelayUs(uint32_t microseconds)
{
  uint32_t started = DWT->CYCCNT;
  uint32_t cycles_per_us = SystemCoreClock / 1000000U;
  uint32_t required = cycles_per_us * microseconds;

  while ((uint32_t)(DWT->CYCCNT - started) < required)
  {
  }
}

static void MPU6050_SetSda(GPIO_PinState state)
{
  /* SET releases the open-drain line; RESET actively pulls it low. */
  HAL_GPIO_WritePin(MPU6050_SDA_GPIO_Port, MPU6050_SDA_Pin, state);
}

static bool MPU6050_ReleaseScl(void)
{
  uint32_t started = DWT->CYCCNT;
  uint32_t timeout_cycles =
      (SystemCoreClock / 1000000U) * MPU6050_SCL_RELEASE_TIMEOUT_US;

  HAL_GPIO_WritePin(MPU6050_SCL_GPIO_Port, MPU6050_SCL_Pin, GPIO_PIN_SET);
  while (HAL_GPIO_ReadPin(MPU6050_SCL_GPIO_Port,
                         MPU6050_SCL_Pin) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - started) >= timeout_cycles)
    {
      return false;
    }
  }
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
  return true;
}

static void MPU6050_PullSclLow(void)
{
  HAL_GPIO_WritePin(MPU6050_SCL_GPIO_Port, MPU6050_SCL_Pin, GPIO_PIN_RESET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
}

static bool MPU6050_I2cStart(void)
{
  MPU6050_SetSda(GPIO_PIN_SET);
  if (!MPU6050_ReleaseScl())
  {
    return false;
  }
  if (HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                      MPU6050_SDA_Pin) == GPIO_PIN_RESET)
  {
    return false;
  }

  MPU6050_SetSda(GPIO_PIN_RESET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
  MPU6050_PullSclLow();
  return true;
}

static void MPU6050_I2cStop(void)
{
  MPU6050_SetSda(GPIO_PIN_RESET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
  (void)MPU6050_ReleaseScl();
  MPU6050_SetSda(GPIO_PIN_SET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
}

static bool MPU6050_I2cWriteByte(uint8_t value)
{
  uint8_t mask;
  bool acknowledged;

  for (mask = 0x80U; mask != 0U; mask >>= 1U)
  {
    MPU6050_SetSda(((value & mask) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
    if (!MPU6050_ReleaseScl())
    {
      return false;
    }
    MPU6050_PullSclLow();
  }

  MPU6050_SetSda(GPIO_PIN_SET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
  if (!MPU6050_ReleaseScl())
  {
    return false;
  }
  acknowledged =
      HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                       MPU6050_SDA_Pin) == GPIO_PIN_RESET;
  MPU6050_PullSclLow();
  return acknowledged;
}

static uint8_t MPU6050_I2cReadByte(bool acknowledge)
{
  uint8_t value = 0U;
  uint8_t bit;

  MPU6050_SetSda(GPIO_PIN_SET);
  for (bit = 0U; bit < 8U; ++bit)
  {
    value <<= 1U;
    if (MPU6050_ReleaseScl() &&
        (HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                          MPU6050_SDA_Pin) == GPIO_PIN_SET))
    {
      value |= 1U;
    }
    MPU6050_PullSclLow();
  }

  MPU6050_SetSda(acknowledge ? GPIO_PIN_RESET : GPIO_PIN_SET);
  MPU6050_DelayUs(MPU6050_I2C_HALF_PERIOD_US);
  (void)MPU6050_ReleaseScl();
  MPU6050_PullSclLow();
  MPU6050_SetSda(GPIO_PIN_SET);
  return value;
}

static bool MPU6050_RecoverI2cBus(void)
{
  uint32_t pulse;

  MPU6050_SetSda(GPIO_PIN_SET);
  for (pulse = 0U; pulse < 9U; ++pulse)
  {
    if (HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                        MPU6050_SDA_Pin) == GPIO_PIN_SET)
    {
      break;
    }
    MPU6050_PullSclLow();
    if (!MPU6050_ReleaseScl())
    {
      return false;
    }
  }
  MPU6050_I2cStop();
  return (HAL_GPIO_ReadPin(MPU6050_SCL_GPIO_Port,
                           MPU6050_SCL_Pin) == GPIO_PIN_SET) &&
         (HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                           MPU6050_SDA_Pin) == GPIO_PIN_SET);
}

static bool MPU6050_ConfigureBus(void)
{
  GPIO_InitTypeDef bus_pins = {0};
  GPIO_InitTypeDef interrupt_pin = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  HAL_GPIO_WritePin(MPU6050_SCL_GPIO_Port,
                    MPU6050_SCL_Pin | MPU6050_SDA_Pin,
                    GPIO_PIN_SET);
  bus_pins.Pin = MPU6050_SCL_Pin | MPU6050_SDA_Pin;
  bus_pins.Mode = GPIO_MODE_OUTPUT_OD;
  bus_pins.Pull = GPIO_PULLUP;
  bus_pins.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &bus_pins);

  /* Sampling is polled, so prevent a disconnected INT wire from floating. */
  interrupt_pin.Pin = MPU6050_INT_Pin;
  interrupt_pin.Mode = GPIO_MODE_INPUT;
  interrupt_pin.Pull = GPIO_PULLDOWN;
  interrupt_pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MPU6050_INT_GPIO_Port, &interrupt_pin);

  return MPU6050_RecoverI2cBus();
}

static bool MPU6050_Probe(void)
{
  bool acknowledged;

  if (!MPU6050_I2cStart())
  {
    return false;
  }
  acknowledged = MPU6050_I2cWriteByte((uint8_t)(MPU6050_I2C_ADDRESS << 1U));
  MPU6050_I2cStop();
  return acknowledged;
}

static bool MPU6050_ReadRegisters(uint8_t address,
                                  uint8_t *data,
                                  uint16_t length)
{
  uint16_t index;

  if ((data == NULL) || (length == 0U) ||
      !MPU6050_I2cStart() ||
      !MPU6050_I2cWriteByte((uint8_t)(MPU6050_I2C_ADDRESS << 1U)) ||
      !MPU6050_I2cWriteByte(address) ||
      !MPU6050_I2cStart() ||
      !MPU6050_I2cWriteByte(
          (uint8_t)((MPU6050_I2C_ADDRESS << 1U) | 1U)))
  {
    MPU6050_I2cStop();
    Fault_Set(FAULT_IMU_IO_ERROR);
    return false;
  }

  for (index = 0U; index < length; ++index)
  {
    data[index] = MPU6050_I2cReadByte(index + 1U < length);
  }
  MPU6050_I2cStop();
  return true;
}

static bool MPU6050_WriteRegister(uint8_t address, uint8_t value)
{
  if (!MPU6050_I2cStart() ||
      !MPU6050_I2cWriteByte((uint8_t)(MPU6050_I2C_ADDRESS << 1U)) ||
      !MPU6050_I2cWriteByte(address) ||
      !MPU6050_I2cWriteByte(value))
  {
    MPU6050_I2cStop();
    Fault_Set(FAULT_IMU_IO_ERROR);
    return false;
  }
  MPU6050_I2cStop();
  return true;
}

static int16_t MPU6050_DecodeInt16(const uint8_t *data)
{
  return (int16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]);
}

bool MPU6050_Init(void)
{
  initialized = false;
  who_am_i = 0U;
  memset(&latest_sample, 0, sizeof(latest_sample));

  if (!MPU6050_ConfigureBus())
  {
    DebugLog_Printf(
        "[MPU6050 I2C] bus not idle: SCL=%u SDA=%u\r\n",
        (unsigned int)HAL_GPIO_ReadPin(MPU6050_SCL_GPIO_Port,
                                      MPU6050_SCL_Pin),
        (unsigned int)HAL_GPIO_ReadPin(MPU6050_SDA_GPIO_Port,
                                      MPU6050_SDA_Pin));
    Fault_Set(FAULT_IMU_IO_ERROR);
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  DebugLog_Write(
      "[MPU6050 I2C] bus idle: PA5=SCL PA7=SDA address=0x68 clock~100kHz\r\n");
  HAL_Delay(MPU6050_POWER_UP_DELAY_MS);

  if (!MPU6050_Probe())
  {
    DebugLog_Write("[MPU6050 I2C] no ACK at address 0x68\r\n");
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  if (!MPU6050_ReadRegisters(MPU6050_REG_WHO_AM_I, &who_am_i, 1U))
  {
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }
  DebugLog_Printf("[MPU6050] WHO_AM_I before reset=0x%02X\r\n",
                  (unsigned int)who_am_i);
  if (who_am_i != MPU6050_WHO_AM_I_VALUE)
  {
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  if (!MPU6050_WriteRegister(MPU6050_REG_PWR_MGMT_1,
                             MPU6050_DEVICE_RESET))
  {
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }
  HAL_Delay(MPU6050_RESET_DELAY_MS);

  if (!MPU6050_ReadRegisters(MPU6050_REG_WHO_AM_I, &who_am_i, 1U) ||
      (who_am_i != MPU6050_WHO_AM_I_VALUE))
  {
    DebugLog_Printf("[MPU6050] WHO_AM_I after reset=0x%02X\r\n",
                    (unsigned int)who_am_i);
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  if (!MPU6050_WriteRegister(MPU6050_REG_PWR_MGMT_1,
                             MPU6050_CLOCK_PLL_X_GYRO) ||
      !MPU6050_WriteRegister(MPU6050_REG_PWR_MGMT_2, 0x00U) ||
      !MPU6050_WriteRegister(MPU6050_REG_SMPLRT_DIV,
                             MPU6050_SAMPLE_RATE_DIV) ||
      !MPU6050_WriteRegister(MPU6050_REG_CONFIG,
                             MPU6050_CONFIG_VALUE) ||
      !MPU6050_WriteRegister(MPU6050_REG_GYRO_CONFIG,
                             MPU6050_GYRO_CONFIG_VALUE) ||
      !MPU6050_WriteRegister(MPU6050_REG_ACCEL_CONFIG,
                             MPU6050_ACCEL_CONFIG_VALUE) ||
      !MPU6050_WriteRegister(MPU6050_REG_ACCEL_CONFIG_2,
                             MPU6050_ACCEL_CONFIG_2_VALUE) ||
      !MPU6050_WriteRegister(MPU6050_REG_INT_ENABLE, 0x00U))
  {
    Fault_Set(FAULT_IMU_INIT_FAILED);
    return false;
  }

  HAL_Delay(MPU6050_SENSOR_START_DELAY_MS);
  Fault_Clear(FAULT_IMU_INIT_FAILED);
  Fault_Clear(FAULT_IMU_IO_ERROR);
  initialized = true;
  return true;
}

bool MPU6050_ReadSample(Mpu6050Sample *sample)
{
  uint8_t data[14];
  uint32_t axis;

  if ((sample == NULL) || !initialized)
  {
    return false;
  }

  memset(sample, 0, sizeof(*sample));
  if (!MPU6050_ReadRegisters(MPU6050_REG_ACCEL_XOUT_H,
                             data, sizeof(data)))
  {
    initialized = false;
    latest_sample.valid = false;
    return false;
  }

  for (axis = 0U; axis < 3U; ++axis)
  {
    sample->accel_raw[axis] = MPU6050_DecodeInt16(&data[axis * 2U]);
    sample->gyro_raw[axis] = MPU6050_DecodeInt16(&data[8U + axis * 2U]);
    sample->accel_mg[axis] =
        ((int32_t)sample->accel_raw[axis] * 1000L) /
        MPU6050_ACCEL_LSB_PER_G;
    sample->gyro_mdps[axis] =
        ((int32_t)sample->gyro_raw[axis] *
         MPU6050_GYRO_SCALE_NUMERATOR) /
        MPU6050_GYRO_SCALE_DENOMINATOR;
  }

  sample->temperature_raw = MPU6050_DecodeInt16(&data[6]);
  sample->temperature_cdeg = MPU6050_TEMP_OFFSET_CDEG +
      ((int32_t)sample->temperature_raw * MPU6050_TEMP_SCALE_NUMERATOR) /
      MPU6050_TEMP_SCALE_DENOMINATOR;
  sample->timestamp_ms = HAL_GetTick();
  sample->valid = true;
  latest_sample = *sample;
  Fault_Clear(FAULT_IMU_IO_ERROR);
  return true;
}

const Mpu6050Sample *MPU6050_GetLatest(void)
{
  return latest_sample.valid ? &latest_sample : NULL;
}

uint8_t MPU6050_GetWhoAmI(void)
{
  return who_am_i;
}

bool MPU6050_IsInitialized(void)
{
  return initialized;
}
