#include "debug_log.h"

#include "app_config.h"
#include "fault.h"
#include "main.h"
#include "usart.h"

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>

#define DEBUG_FORMAT_BUFFER_SIZE 512U

static uint8_t tx_buffer[DEBUG_LOG_TX_BUFFER_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;
static volatile uint16_t tx_active_length;
static volatile bool tx_busy;
static volatile uint32_t dropped_byte_count;

static void DebugLog_StartTransmit(void)
{
  uint32_t primask;
  uint16_t length;

  primask = __get_PRIMASK();
  __disable_irq();
  if (tx_busy || (tx_head == tx_tail))
  {
    if (primask == 0U)
    {
      __enable_irq();
    }
    return;
  }

  length = (tx_head > tx_tail) ?
      (uint16_t)(tx_head - tx_tail) :
      (uint16_t)(DEBUG_LOG_TX_BUFFER_SIZE - tx_tail);
  tx_active_length = length;
  tx_busy = true;
  if (primask == 0U)
  {
    __enable_irq();
  }

  if (HAL_UART_Transmit_IT(&huart3, &tx_buffer[tx_tail], length) != HAL_OK)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    tx_busy = false;
    tx_active_length = 0U;
    if (primask == 0U)
    {
      __enable_irq();
    }
    Fault_Set(FAULT_DEBUG_UART_ERROR);
  }
}

void DebugLog_Init(void)
{
  tx_head = 0U;
  tx_tail = 0U;
  tx_active_length = 0U;
  tx_busy = false;
  dropped_byte_count = 0U;
}

void DebugLog_Write(const char *message)
{
  uint32_t primask;

  if (message == NULL)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  while (*message != '\0')
  {
    uint16_t next = (uint16_t)(tx_head + 1U);
    if (next >= DEBUG_LOG_TX_BUFFER_SIZE)
    {
      next = 0U;
    }
    if (next == tx_tail)
    {
      ++dropped_byte_count;
      ++message;
      continue;
    }
    tx_buffer[tx_head] = (uint8_t)*message;
    tx_head = next;
    ++message;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
  DebugLog_StartTransmit();
}

void DebugLog_Printf(const char *format, ...)
{
  char buffer[DEBUG_FORMAT_BUFFER_SIZE];
  va_list args;
  int length;

  if (format == NULL)
  {
    return;
  }
  va_start(args, format);
  length = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  if (length > 0)
  {
    buffer[sizeof(buffer) - 1U] = '\0';
    DebugLog_Write(buffer);
  }
}

void DebugLog_OnTxComplete(void)
{
  tx_tail = (uint16_t)(tx_tail + tx_active_length);
  if (tx_tail >= DEBUG_LOG_TX_BUFFER_SIZE)
  {
    tx_tail = (uint16_t)(tx_tail - DEBUG_LOG_TX_BUFFER_SIZE);
  }
  tx_active_length = 0U;
  tx_busy = false;
  DebugLog_StartTransmit();
}

void DebugLog_OnError(void)
{
  tx_active_length = 0U;
  tx_busy = false;
  Fault_Set(FAULT_DEBUG_UART_ERROR);
  DebugLog_StartTransmit();
}

uint32_t DebugLog_GetDroppedByteCount(void)
{
  return dropped_byte_count;
}

uint32_t DebugLog_GetFreeByteCount(void)
{
  uint32_t primask = __get_PRIMASK();
  uint16_t head;
  uint16_t tail;
  uint32_t used;

  __disable_irq();
  head = tx_head;
  tail = tx_tail;
  if (primask == 0U) { __enable_irq(); }
  used = (head >= tail) ? (uint32_t)(head - tail) :
      (uint32_t)(DEBUG_LOG_TX_BUFFER_SIZE - tail + head);
  return DEBUG_LOG_TX_BUFFER_SIZE - 1U - used;
}
