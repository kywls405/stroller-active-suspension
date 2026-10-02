#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdbool.h>
#include <stdint.h>

bool SDLogger_Init(void);
void SDLogger_Task(bool armed);
bool SDLogger_Flush(void);
bool SDLogger_IsMounted(void);
uint32_t SDLogger_GetBufferedCount(void);
uint32_t SDLogger_GetWrittenCount(void);
uint32_t SDLogger_GetDroppedCount(void);

#endif /* SD_LOGGER_H */
