#ifndef FAULT_H
#define FAULT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  FAULT_NONE                    = 0UL,
  FAULT_IMU_INIT_FAILED         = (1UL << 0),
  FAULT_IMU_IO_ERROR            = (1UL << 1),
  FAULT_IMU_SPI_ERROR           = FAULT_IMU_IO_ERROR,
  FAULT_UART2_ERROR             = (1UL << 2),
  FAULT_CONTROL_OVERRUN         = (1UL << 3),
  FAULT_INVALID_MOTOR_COMMAND   = (1UL << 4),
  FAULT_ENCODER_INVALID         = (1UL << 5),
  FAULT_MOTOR_INIT_FAILED       = (1UL << 6),
  FAULT_ENCODER_INIT_FAILED     = (1UL << 7),
  FAULT_SCHEDULER_INIT_FAILED   = (1UL << 8),
  FAULT_INVALID_CONTROL_DT      = (1UL << 9),
  FAULT_INVALID_CONTROL_OUTPUT  = (1UL << 10),
  FAULT_ENCODER_DELTA_EXCEEDED  = (1UL << 11),
  FAULT_POSITION_LIMIT          = (1UL << 12),
  FAULT_COMMAND_TIMEOUT         = (1UL << 13),
  FAULT_EMERGENCY_STOP          = (1UL << 14),
  FAULT_INTERNAL_STATE          = (1UL << 15),
  FAULT_UNO_TX_DROP             = (1UL << 16),
  FAULT_UNO_TX_ERROR            = (1UL << 17),
  FAULT_DEBUG_RX_OVERFLOW       = (1UL << 18),
  FAULT_DEBUG_UART_ERROR        = (1UL << 19),
  FAULT_SD_INIT_ERROR           = (1UL << 20),
  FAULT_SD_WRITE_ERROR          = (1UL << 21),
  FAULT_SD_LOG_OVERFLOW         = (1UL << 22),
  FAULT_BODY_PD_BUDGET          = (1UL << 23) /* Historical v6 bit; v8 uses named stop reasons, not a 0x0400 alias. */
} FaultFlag;

#define FAULT_CRITICAL_MASK \
  ((uint32_t)(FAULT_IMU_INIT_FAILED | FAULT_IMU_IO_ERROR | \
              FAULT_CONTROL_OVERRUN | FAULT_INVALID_MOTOR_COMMAND | \
              FAULT_ENCODER_INVALID | FAULT_MOTOR_INIT_FAILED | \
              FAULT_ENCODER_INIT_FAILED | FAULT_SCHEDULER_INIT_FAILED | \
              FAULT_INVALID_CONTROL_DT | FAULT_INVALID_CONTROL_OUTPUT | \
              FAULT_ENCODER_DELTA_EXCEEDED | FAULT_POSITION_LIMIT | \
              FAULT_COMMAND_TIMEOUT | FAULT_EMERGENCY_STOP | \
              FAULT_INTERNAL_STATE))

void Fault_Init(void);
void Fault_Set(FaultFlag fault);
void Fault_Clear(FaultFlag fault);
void Fault_ClearAll(void);
uint32_t Fault_GetFlags(void);
/* Existing wire field is 16 bits; preserve actual low-bit fault meanings. */
uint16_t Fault_GetTelemetryFlags(void);
FaultFlag Fault_GetLast(void);
bool Fault_HasAny(void);
bool Fault_HasCritical(void);

#endif /* FAULT_H */
