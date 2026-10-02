#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int16_t accel_raw[3];
  int16_t gyro_raw[3];
  int16_t temperature_raw;
  int32_t accel_mg[3];
  int32_t gyro_mdps[3];
  int32_t temperature_cdeg;
  uint32_t timestamp_ms;
  bool valid;
} Mpu6050Sample;

bool MPU6050_Init(void);
bool MPU6050_ReadSample(Mpu6050Sample *sample);
const Mpu6050Sample *MPU6050_GetLatest(void);
uint8_t MPU6050_GetWhoAmI(void);
bool MPU6050_IsInitialized(void);

#endif /* MPU6050_H */
