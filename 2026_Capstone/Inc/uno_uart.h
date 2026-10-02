#ifndef UNO_UART_H
#define UNO_UART_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t sequence;
  uint32_t arduino_uptime_ms;
  uint32_t received_tick_ms;
  bool active_enabled;
  bool active_override_valid; /* Explicit web ON/OFF, not a boot/default heartbeat. */
  bool autonomy_protocol;
  bool seat_imu_valid;
  float seat_accel_mps2[3];
  float seat_gyro_rads[3];
  bool valid;
} UnoControlCommand;

bool UNO_UART_Init(void);
void UNO_UART_Task(void);
void UNO_UART_OnTxComplete(void);
void UNO_UART_OnRxComplete(void);
void UNO_UART_OnError(void);
bool UNO_UART_IsReady(void);
uint32_t UNO_UART_GetSequence(void);
uint32_t UNO_UART_GetSentFrameCount(void);
uint32_t UNO_UART_GetDropCount(void);
uint32_t UNO_UART_GetReceivedPingCount(void);
uint32_t UNO_UART_GetLastPingSequence(void);
uint32_t UNO_UART_GetLastArduinoUptimeMs(void);
uint32_t UNO_UART_GetRxCrcErrorCount(void);
bool UNO_UART_GetControlCommand(UnoControlCommand *command);
bool UNO_UART_IsControlFresh(uint32_t timeout_ms);
uint32_t UNO_UART_GetReceivedControlCount(void);

#endif /* UNO_UART_H */
