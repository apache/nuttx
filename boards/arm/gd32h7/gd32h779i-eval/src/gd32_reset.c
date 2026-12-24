/****************************************************************************
 * boards/arm/gd32h7/gd32h779i-eval/src/gd32_reset.c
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
#include <syslog.h>
#include <sys/boardctl.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>

#include "arm_internal.h"
#include "hardware/gd32h7_rcu.h"

#include "gd32h779i-eval.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_BOARDCTL_RESET_CAUSE
/* RCU_RSTSCK as read by gd32_reset_cause_latch() */

static uint32_t g_rstsck;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_BOARDCTL_RESET_CAUSE
/****************************************************************************
 * Name: gd32_reset_cause_latch
 *
 * Description:
 *   Save the reset flags of RCU_RSTSCK and clear them.  The flags are
 *   sticky: unless a bootloader that runs first clears them, the value
 *   read here holds every reset since the previous boot of NuttX.
 *
 ****************************************************************************/

void gd32_reset_cause_latch(void)
{
  g_rstsck = getreg32(GD32H7_RCU_RSTSCK);
  modifyreg32(GD32H7_RCU_RSTSCK, 0, RCU_RSTSCK_RSTFC);

  syslog(LOG_INFO, "reset flags 0x%08" PRIx32 ":%s%s%s%s%s%s%s\n",
         g_rstsck,
         (g_rstsck & RCU_RSTSCK_FWDGTRSTF) ? " FWDGT" : "",
         (g_rstsck & RCU_RSTSCK_WWDGTRSTF) ? " WWDGT" : "",
         (g_rstsck & RCU_RSTSCK_LPRSTF) ? " LP" : "",
         (g_rstsck & RCU_RSTSCK_SWRSTF) ? " SW" : "",
         (g_rstsck & RCU_RSTSCK_PORRSTF) ? " POR" : "",
         (g_rstsck & RCU_RSTSCK_BORRSTF) ? " BOR" : "",
         (g_rstsck & RCU_RSTSCK_EPRSTF) ? " EP" : "");
}

/****************************************************************************
 * Name: board_reset_cause
 *
 * Description:
 *   Return the cause of the last reset, from the flags saved by
 *   gd32_reset_cause_latch().  For a watchdog, flag is the number of its
 *   /dev/watchdogN.  When several flags are set, the watchdogs win, then
 *   low power, software, power-on, brown-out and the NRST pin: every
 *   internal reset also drives NRST and sets EPRSTF.
 *
 ****************************************************************************/

int board_reset_cause(FAR struct boardioc_reset_cause_s *cause)
{
  cause->flag = 0;

  if (g_rstsck & RCU_RSTSCK_FWDGTRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CPU_MWDT;  /* /dev/watchdog0 */
    }
  else if (g_rstsck & RCU_RSTSCK_WWDGTRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CPU_MWDT;
      cause->flag  = 1;                     /* /dev/watchdog1 */
    }
  else if (g_rstsck & RCU_RSTSCK_LPRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_LOWPOWER;
    }
  else if (g_rstsck & RCU_RSTSCK_SWRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CPU_SOFT;
    }
  else if (g_rstsck & RCU_RSTSCK_PORRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_SYS_CHIPPOR;
    }
  else if (g_rstsck & RCU_RSTSCK_BORRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_SYS_BOR;
    }
  else if (g_rstsck & RCU_RSTSCK_EPRSTF)
    {
      cause->cause = BOARDIOC_RESETCAUSE_PIN;
    }
  else
    {
      cause->cause = BOARDIOC_RESETCAUSE_UNKOWN;
    }

  return OK;
}
#endif /* CONFIG_BOARDCTL_RESET_CAUSE */

#ifdef CONFIG_BOARDCTL_RESET

/****************************************************************************
 * Name: board_reset
 *
 * Description:
 *   Reset the board.  Called by the "reset" NSH command and by
 *   boardctl(BOARDIOC_RESET).
 *
 * Input Parameters:
 *   status - Reset status, ignored here.
 *
 * Returned Value:
 *   Does not return.
 *
 ****************************************************************************/

int board_reset(int status)
{
  up_systemreset();
  return 0;
}

#endif /* CONFIG_BOARDCTL_RESET */
