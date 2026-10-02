#ifndef DEBUG_CLI_H
#define DEBUG_CLI_H

#include <stdbool.h>

bool DebugCLI_Init(void);
void DebugCLI_Task(void);
void DebugCLI_OnRxComplete(void);
void DebugCLI_OnError(void);

#endif /* DEBUG_CLI_H */
