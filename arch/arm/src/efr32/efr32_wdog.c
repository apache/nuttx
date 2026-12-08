/****************************************************************************
 * arch/arm/src/efr32/efr32_wdog.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <inttypes.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/timers/watchdog.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_memorymap.h"
#include "hardware/efr32_wdog.h"
#include "efr32_wdog.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The watchdog runs from the ULFRCO, nominally 1 kHz (0.944 - 1.095 kHz
 * over the operating range), so one clock is about one millisecond.
 */

#define WDOG_CLOCK_FREQUENCY  1000

/* Timeout of PERSEL n, in clocks: 2^(n + 3) + 1 (9 to 262145) */

#define WDOG_PERSEL_MAX       15
#define WDOG_PERSEL_CLOCKS(n) ((UINT32_C(1) << ((n) + 3)) + 1)

#define WDOG_PERSEL_MSEC(n) \
  ((uint32_t)(((uint64_t)WDOG_PERSEL_CLOCKS(n) * MSEC_PER_SEC + \
               WDOG_CLOCK_FREQUENCY - 1) / WDOG_CLOCK_FREQUENCY))

/* Keep counting in EM1-EM3 so that sleep does not stop the watchdog.  It
 * stops while the core is halted by a debugger (DEBUGRUN clear).
 */

#define WDOG_CFG_DEFAULT \
  (WDOG_CFG_EM1RUN | WDOG_CFG_EM2RUN | WDOG_CFG_EM3RUN)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* The lower half state; cast-compatible with watchdog_lowerhalf_s */

struct efr32_wdog_s
{
  FAR const struct watchdog_ops_s *ops; /* Lower half operations */
  uintptr_t base;                       /* WDOG register base */
  uintptr_t clken;                      /* CMU_CLKENn SET alias */
  uint32_t  clkenbit;                   /* Bus clock bit in CMU_CLKENn */
  uintptr_t clkctrl;                    /* CMU_WDOGnCLKCTRL */
  uint32_t  timeout;                    /* Nominal timeout (ms) */
  clock_t   lastping;                   /* Time of the last clear */
  uint8_t   persel;                     /* Timeout selection */
  bool      started;                    /* The watchdog is running */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int efr32_wdog_start(FAR struct watchdog_lowerhalf_s *lower);
static int efr32_wdog_stop(FAR struct watchdog_lowerhalf_s *lower);
static int efr32_wdog_keepalive(FAR struct watchdog_lowerhalf_s *lower);
static int efr32_wdog_getstatus(FAR struct watchdog_lowerhalf_s *lower,
                                FAR struct watchdog_status_s *status);
static int efr32_wdog_settimeout(FAR struct watchdog_lowerhalf_s *lower,
                                 uint32_t timeout);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct watchdog_ops_s g_efr32_wdog_ops =
{
  .start      = efr32_wdog_start,
  .stop       = efr32_wdog_stop,
  .keepalive  = efr32_wdog_keepalive,
  .getstatus  = efr32_wdog_getstatus,
  .settimeout = efr32_wdog_settimeout,
  .capture    = NULL,
  .ioctl      = NULL,
};

#ifdef CONFIG_EFR32_WDOG0
static struct efr32_wdog_s g_efr32_wdog0 =
{
  .ops      = &g_efr32_wdog_ops,
  .base     = EFR32_WDOG0_BASE,
  .clken    = EFR32_CMU_CLKEN0_SET,
  .clkenbit = CMU_CLKEN0_WDOG0,
  .clkctrl  = EFR32_CMU_WDOG0CLKCTRL,
};
#endif

#ifdef CONFIG_EFR32_WDOG1
static struct efr32_wdog_s g_efr32_wdog1 =
{
  .ops      = &g_efr32_wdog_ops,
  .base     = EFR32_WDOG1_BASE,
  .clken    = EFR32_CMU_CLKEN1_SET,
  .clkenbit = CMU_CLKEN1_WDOG1,
  .clkctrl  = EFR32_CMU_WDOG1CLKCTRL,
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_wdog_waitsync
 *
 * Description:
 *   Wait until a write to WDOG_CMD has reached the watchdog clock domain
 *   (3-4 watchdog clocks).  Writing WDOG_CMD again, or disabling the
 *   watchdog, while a write is pending causes a bus fault.
 *
 ****************************************************************************/

static void efr32_wdog_waitsync(FAR struct efr32_wdog_s *priv)
{
  while ((getreg32(priv->base + EFR32_WDOG_SYNCBUSY_OFFSET) &
          WDOG_SYNCBUSY_CMD) != 0)
    {
    }
}

/****************************************************************************
 * Name: efr32_wdog_disable
 *
 * Description:
 *   Disable the watchdog, which also resets its counter.
 *
 ****************************************************************************/

static void efr32_wdog_disable(FAR struct efr32_wdog_s *priv)
{
  efr32_wdog_waitsync(priv);
  putreg32(0, priv->base + EFR32_WDOG_EN_OFFSET);

  while ((getreg32(priv->base + EFR32_WDOG_EN_OFFSET) &
          WDOG_EN_DISABLING) != 0)
    {
    }
}

/****************************************************************************
 * Name: efr32_wdog_enable
 *
 * Description:
 *   Configure and enable a disabled watchdog, then clear its counter.
 *   WDOG_CFG may only be written while the watchdog is disabled.
 *
 ****************************************************************************/

static void efr32_wdog_enable(FAR struct efr32_wdog_s *priv)
{
  putreg32(WDOG_CFG_DEFAULT | WDOG_CFG_PERSEL(priv->persel),
           priv->base + EFR32_WDOG_CFG_OFFSET);
  putreg32(WDOG_EN_EN, priv->base + EFR32_WDOG_EN_OFFSET);
  putreg32(WDOG_CMD_CLEAR, priv->base + EFR32_WDOG_CMD_OFFSET);
  priv->lastping = clock_systime_ticks();
}

/****************************************************************************
 * Name: efr32_wdog_start
 *
 * Description:
 *   Start the watchdog with the current timeout.
 *
 ****************************************************************************/

static int efr32_wdog_start(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct efr32_wdog_s *priv = (FAR struct efr32_wdog_s *)lower;
  irqstate_t flags;

  wdinfo("started=%d\n", priv->started);

  flags = enter_critical_section();
  if (!priv->started)
    {
      efr32_wdog_enable(priv);
      priv->started = true;
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_wdog_stop
 *
 * Description:
 *   Stop the watchdog.
 *
 ****************************************************************************/

static int efr32_wdog_stop(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct efr32_wdog_s *priv = (FAR struct efr32_wdog_s *)lower;
  irqstate_t flags;

  wdinfo("Entry\n");

  flags = enter_critical_section();
  efr32_wdog_disable(priv);
  priv->started = false;
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_wdog_keepalive
 *
 * Description:
 *   Clear the watchdog counter.  If the previous clear is still being
 *   synchronized it will clear the counter, so no new write is made.
 *
 ****************************************************************************/

static int efr32_wdog_keepalive(FAR struct watchdog_lowerhalf_s *lower)
{
  FAR struct efr32_wdog_s *priv = (FAR struct efr32_wdog_s *)lower;
  irqstate_t flags;

  flags = enter_critical_section();
  if ((getreg32(priv->base + EFR32_WDOG_SYNCBUSY_OFFSET) &
       WDOG_SYNCBUSY_CMD) == 0)
    {
      putreg32(WDOG_CMD_CLEAR, priv->base + EFR32_WDOG_CMD_OFFSET);
    }

  priv->lastping = clock_systime_ticks();
  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Name: efr32_wdog_getstatus
 *
 * Description:
 *   Report the state of the watchdog.  The counter cannot be read, so the
 *   time left is estimated from the system time of the last clear.
 *
 ****************************************************************************/

static int efr32_wdog_getstatus(FAR struct watchdog_lowerhalf_s *lower,
                                FAR struct watchdog_status_s *status)
{
  FAR struct efr32_wdog_s *priv = (FAR struct efr32_wdog_s *)lower;
  uint32_t elapsed;

  status->flags    = WDFLAGS_RESET;
  status->timeout  = priv->timeout;
  status->timeleft = priv->timeout;

  if (priv->started)
    {
      status->flags |= WDFLAGS_ACTIVE;
      elapsed = TICK2MSEC(clock_systime_ticks() - priv->lastping);
      status->timeleft = elapsed < priv->timeout ?
                         priv->timeout - elapsed : 0;
    }

  wdinfo("flags=%08" PRIx32 " timeout=%" PRIu32 " timeleft=%" PRIu32 "\n",
         status->flags, status->timeout, status->timeleft);
  return OK;
}

/****************************************************************************
 * Name: efr32_wdog_settimeout
 *
 * Description:
 *   Select the shortest timeout that is not shorter than 'timeout' (in
 *   milliseconds).  The hardware has 16 power-of-two steps from 9 ms to
 *   262 s; the selected value is reported by getstatus.
 *
 ****************************************************************************/

static int efr32_wdog_settimeout(FAR struct watchdog_lowerhalf_s *lower,
                                 uint32_t timeout)
{
  FAR struct efr32_wdog_s *priv = (FAR struct efr32_wdog_s *)lower;
  irqstate_t flags;
  int persel;

  wdinfo("timeout=%" PRIu32 "\n", timeout);

  if (timeout == 0 || timeout > WDOG_PERSEL_MSEC(WDOG_PERSEL_MAX))
    {
      wderr("ERROR: timeout %" PRIu32 " out of range (1-%" PRIu32 ")\n",
            timeout, WDOG_PERSEL_MSEC(WDOG_PERSEL_MAX));
      return -EINVAL;
    }

  for (persel = 0; WDOG_PERSEL_MSEC(persel) < timeout; persel++)
    {
    }

  flags = enter_critical_section();
  priv->persel  = persel;
  priv->timeout = WDOG_PERSEL_MSEC(persel);

  /* WDOG_CFG can only be changed while the watchdog is disabled */

  if (priv->started)
    {
      efr32_wdog_disable(priv);
      efr32_wdog_enable(priv);
    }

  leave_critical_section(flags);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_wdog_initialize
 *
 * Description:
 *   Initialize watchdog WDOG0 or WDOG1 and register it as 'devpath'.
 *
 ****************************************************************************/

int efr32_wdog_initialize(FAR const char *devpath, int wdog)
{
  FAR struct efr32_wdog_s *priv;

  switch (wdog)
    {
#ifdef CONFIG_EFR32_WDOG0
      case 0:
        priv = &g_efr32_wdog0;
        break;
#endif
#ifdef CONFIG_EFR32_WDOG1
      case 1:
        priv = &g_efr32_wdog1;
        break;
#endif
      default:
        return -ENODEV;
    }

  /* Enable the register clock and select the ULFRCO */

  putreg32(priv->clkenbit, priv->clken);
  modifyreg32(priv->clkctrl, CMU_WDOGCLKCTRL_CLKSEL_MASK,
              CMU_WDOGCLKCTRL_CLKSEL_ULFRCO);

  /* A locked watchdog cannot be reconfigured */

  if ((getreg32(priv->base + EFR32_WDOG_STATUS_OFFSET) &
       WDOG_STATUS_LOCK) != 0)
    {
      wderr("ERROR: WDOG%d is locked\n", wdog);
      return -EPERM;
    }

  /* Start from a known state: stopped, with the longest timeout (the reset
   * value of PERSEL).
   */

  efr32_wdog_disable(priv);
  priv->persel  = WDOG_PERSEL_MAX;
  priv->timeout = WDOG_PERSEL_MSEC(WDOG_PERSEL_MAX);
  priv->started = false;

  if (watchdog_register(devpath,
                        (FAR struct watchdog_lowerhalf_s *)priv) == NULL)
    {
      wderr("ERROR: watchdog_register(%s) failed\n", devpath);
      return -ENOMEM;
    }

  return OK;
}
