/* Actual register-sequence header with mock registers/ticks; no MCU access. */
#define __MAIN_H
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
typedef struct { volatile uint32_t KR, PR, RLR, SR; } MockIwdg;
static MockIwdg mock_iwdg;
#define IWDG (&mock_iwdg)
#define IWDG_SR_PVU 1U
#define IWDG_SR_RVU 2U
static uint32_t tick, clear_after;
static bool frozen_tick;
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void) { return irq_mask; }
static uint32_t HAL_GetTick(void)
{
  if (frozen_tick) { return tick; }
  ++tick;
  if (tick == clear_after) { mock_iwdg.SR = 0U; }
  return tick;
}
#include "app_watchdog.h"

int main(void)
{
  mock_iwdg.SR = 0U; tick = 100U; clear_after = 0U;
  assert(AppWatchdog_Start());
  assert(mock_iwdg.KR == 0xAAAAU && mock_iwdg.PR == 3U && mock_iwdg.RLR == 249U);
  mock_iwdg.KR = 0U; AppWatchdog_Refresh(); assert(mock_iwdg.KR == 0xAAAAU);
  mock_iwdg.KR = 0U; frozen_tick = true;
  AppWatchdog_Refresh(); assert(mock_iwdg.KR == 0U); /* Dead tick never gets petted. */
  frozen_tick = false; irq_mask = 1U;
  AppWatchdog_Refresh(); assert(mock_iwdg.KR == 0U);
  irq_mask = 0U; AppWatchdog_Refresh(); assert(mock_iwdg.KR == 0xAAAAU);
  mock_iwdg.SR = IWDG_SR_PVU | IWDG_SR_RVU; tick = 100U; clear_after = 110U;
  assert(AppWatchdog_Start()); assert(tick == 110U);
  mock_iwdg.SR = IWDG_SR_PVU; tick = 100U; clear_after = 0U;
  assert(!AppWatchdog_Start()); assert(mock_iwdg.KR == 0x5555U);
  mock_iwdg.SR = IWDG_SR_RVU; tick = UINT32_MAX-49U; clear_after = 20U;
  assert(AppWatchdog_Start()); /* Status-update timeout handles tick wrap. */
  puts("IWDG register configuration/refresh/update-timeout tests passed (mock only)");
  return 0;
}
