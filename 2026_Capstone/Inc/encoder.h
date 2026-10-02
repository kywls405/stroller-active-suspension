#ifndef ENCODER_H
#define ENCODER_H

#include "app_types.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t raw_count;
  int32_t delta_count;
  int64_t relative_count;
  float count_per_second;
  float position_revolutions;
  float rpm;
  int8_t direction_sign;
  bool position_valid;
  bool rpm_valid;
} EncoderState;

typedef struct
{
  uint32_t timer_number;
  uint32_t cnt;
  uint32_t arr;
  uint32_t psc;
  uint32_t cr1;
  uint32_t smcr;
  uint32_t ccmr1;
  uint32_t ccer;
  uint8_t a_mode;
  uint8_t b_mode;
  uint8_t a_af;
  uint8_t b_af;
  uint8_t a_pull;
  uint8_t b_pull;
  uint8_t ab;
} EncoderHardwareSnapshot;

typedef struct
{
  uint32_t samples;
  uint32_t elapsed_cycles;
  uint32_t max_gap_cycles;
  uint32_t a_edges;
  uint32_t b_edges;
  uint32_t invalid_transitions;
  int32_t sampled_net;
  int32_t timer_delta;
  uint32_t raw_start;
  uint32_t raw_end;
  uint32_t system_core_clock;
  bool cycle_counter_available;
} EncoderInputProbe;

void Encoder_Init(void);
bool Encoder_StartAll(void);
void Encoder_Zero(MotorId id);
void Encoder_ZeroAll(void);
void Encoder_UpdateAll(float dt_s);
/* Resynchronize after a declared passive capture gap without changing zero. */
void Encoder_SynchronizeRawCounts(void);
uint32_t Encoder_GetRawCount(MotorId id);
int64_t Encoder_GetRelativeCount(MotorId id);
int32_t Encoder_GetDelta(MotorId id);
float Encoder_GetSpeedCountsPerSecond(MotorId id);
float Encoder_GetPosition(MotorId id);
bool Encoder_GetInputLevels(MotorId id, bool *channel_a_high,
                            bool *channel_b_high);
bool Encoder_SetDirectionSign(MotorId id, int8_t direction_sign);
bool Encoder_SetCountsPerRevolution(MotorId id, float counts_per_revolution);
const EncoderState *Encoder_GetState(MotorId id);
bool Encoder_ReadHardwareSnapshot(MotorId id, EncoderHardwareSnapshot *snapshot);
/* Bounded <=10 ms, interrupts remain enabled; sampled edges are lower bounds. */
bool Encoder_ProbeInputs(MotorId id, EncoderInputProbe *probe);

/* Compatibility names retained for existing callers. */
void Encoder_Reset(MotorId id);
int64_t Encoder_GetPositionCount(MotorId id);
float Encoder_GetSpeedCps(MotorId id);

#endif /* ENCODER_H */
