#ifndef WATCHDOG_H
#define WATCHDOG_H

/* IWDG (independent watchdog), clocked by LSI (~37 kHz, 26..56 kHz on L0).
 * The bootloader starts it. Once started only a reset stops it, so it keeps
 * running after the jump and the application MUST feed it too.
 *
 * Prescaler /64, reload 4095 -> 4095 * 64 / LSI:
 *   ~7.1 s at 37 kHz, ~4.7 s in the worst case (56 kHz).
 * The longest wait in the bootloader is 1 s (packet wait), 100 ms in the app.
 * This same file is used by both the bootloader and the app project.       */

#include "main.h"

#define WDT_KEY_START     0xCCCCU
#define WDT_KEY_UNLOCK    0x5555U
#define WDT_KEY_FEED      0xAAAAU
#define WDT_PRESCALER_64  4U
#define WDT_RELOAD        4095U

static inline void watchdog_start(void)
{
  /* Stop the watchdog while a debugger halts the CPU (breakpoint) */
  __HAL_RCC_DBGMCU_CLK_ENABLE();
  __HAL_DBGMCU_FREEZE_IWDG();

  IWDG->KR  = WDT_KEY_START;            /* also turns LSI on */
  IWDG->KR  = WDT_KEY_UNLOCK;           /* make PR and RLR writable */
  IWDG->PR  = WDT_PRESCALER_64;
  IWDG->RLR = WDT_RELOAD;
  while (IWDG->SR != 0U) {}             /* wait for the values to reach the IWDG clock domain */
  IWDG->KR  = WDT_KEY_FEED;
}

/* Harmless if the watchdog is not running. */
static inline void watchdog_feed(void)
{
  IWDG->KR = WDT_KEY_FEED;
}

#endif /* WATCHDOG_H */
