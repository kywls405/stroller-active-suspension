#ifndef LSM6DSO_H
#define LSM6DSO_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  int16_t accel_raw[3];
  int16_t gyro_raw[3];
  float accel_mps2[3];
  float gyro_rads[3];
  uint32_t timestamp_ms;
  bool valid;
} ImuSample;

bool LSM6DSO_Init(void);
uint8_t LSM6DSO_ReadWhoAmI(void);
bool LSM6DSO_CheckWhoAmI(void);
uint8_t LSM6DSO_GetWhoAmI(void);
bool LSM6DSO_ReadRaw(int16_t accel_raw[3], int16_t gyro_raw[3]);
bool LSM6DSO_ReadScaled(ImuSample *sample);
bool LSM6DSO_ReadSample(ImuSample *sample);
void LSM6DSO_OnDataReady(void);
bool LSM6DSO_IsDataReady(void);
bool LSM6DSO_CalibrateGyro(void);
const ImuSample *LSM6DSO_GetLatest(void);
const ImuSample *LSM6DSO_GetLatestSample(void);
bool LSM6DSO_IsInitialized(void);

#endif /* LSM6DSO_H */
