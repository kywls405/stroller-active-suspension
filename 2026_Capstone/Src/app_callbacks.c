#include "debug_cli.h"
#include "debug_log.h"
#include "main.h"
#include "uno_uart.h"

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart->Instance == USART3))
  {
    DebugLog_OnTxComplete();
  }
  else if ((huart != NULL) && (huart->Instance == USART2))
  {
    UNO_UART_OnTxComplete();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart->Instance == USART3))
  {
    DebugCLI_OnRxComplete();
  }
  else if ((huart != NULL) && (huart->Instance == USART2))
  {
    UNO_UART_OnRxComplete();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if ((huart != NULL) && (huart->Instance == USART3))
  {
    DebugLog_OnError();
    DebugCLI_OnError();
  }
  else if ((huart != NULL) && (huart->Instance == USART2))
  {
    UNO_UART_OnError();
  }
}
