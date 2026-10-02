#ifndef DEBUG_LOG_H
#define DEBUG_LOG_H

#include <stddef.h>
#include <stdint.h>

void DebugLog_Init(void);
void DebugLog_Write(const char *message);
void DebugLog_Printf(const char *format, ...);
void DebugLog_OnTxComplete(void);
void DebugLog_OnError(void);
uint32_t DebugLog_GetDroppedByteCount(void);
uint32_t DebugLog_GetFreeByteCount(void);

#endif /* DEBUG_LOG_H */
