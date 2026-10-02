#ifndef APP_WATCHDOG_H
#define APP_WATCHDOG_H

#include "app_config.h"
#include "main.h"
#include <stdbool.h>

/* STM32F405 RM0090 IWDG sequence. Header-only: no generated HAL/build changes.
 * Main starts this after slow initialization, then pets ONLY after App_Task.
 * Nominal timeout is 250 ms; actual LSI tolerance changes it. No debug freeze
 * is requested here. This is not a 24 V voltage/current or end-stop monitor. */
#if APP_IWDG_ENABLED != 0
static uint32_t app_watchdog_last_tick;
#endif
static inline bool AppWatchdog_Start(void)
{
#if APP_IWDG_ENABLED != 0
  uint32_t started = HAL_GetTick();
  app_watchdog_last_tick = started;
  _Static_assert(APP_IWDG_RELOAD <= 4095U, "IWDG reload exceeds 12 bits");
  IWDG->KR = 0xCCCCU;
  IWDG->KR = 0x5555U;
  IWDG->PR = 3U; /* LSI / 32 */
  IWDG->RLR = APP_IWDG_RELOAD;
  while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) {
    if ((uint32_t)(HAL_GetTick()-started) > 100U) { return false; }
  }
  IWDG->KR = 0xAAAAU;
#endif
  return true;
}

static inline void AppWatchdog_Refresh(void)
{
#if APP_IWDG_ENABLED != 0
  uint32_t now = HAL_GetTick();
  /* A spinning foreground with a dead SysTick or masked IRQs is NOT healthy.
   * Allow at most one reload per new tick after a completed foreground task. */
  if (now != app_watchdog_last_tick && __get_PRIMASK() == 0U) {
    app_watchdog_last_tick = now;
    IWDG->KR = 0xAAAAU;
  }
#endif
}

#endif
