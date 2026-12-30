/****************************************************************************
 * arch/arm/src/efr32/efr32_lfxo.c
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

#include <errno.h>
#include <stdint.h>

#include <nuttx/arch.h>

#include "arm_internal.h"
#include "hardware/efr32_cmu.h"
#include "hardware/efr32_lfxo.h"
#include "efr32_lfxo.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Crystal mode, with the 4096 cycle start-up delay that the reference manual
 * recommends.
 */

#define LFXO_CFG_VALUE      (LFXO_CFG_AGC | LFXO_CFG_MODE_XTAL | \
                             LFXO_CFG_TIMEOUT_CYCLES4K)
#define LFXO_CAL_VALUE      (LFXO_CAL_CAPTUNE(CONFIG_EFR32_LFXO_CTUNE) | \
                             LFXO_CAL_GAIN(CONFIG_EFR32_LFXO_GAIN))

/* Time limits.  The crystal starts in 52 ms (typical), and the start-up
 * delay takes another 125 ms.
 */

#define LFXO_POLL_US        100
#define LFXO_START_POLLS    (1000000 / LFXO_POLL_US)
#define LFXO_STOP_POLLS     (10000 / LFXO_POLL_US)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_lfxo_waitstatus
 *
 * Description:
 *   Wait until the bits of 'mask' in LFXO_STATUS are equal to 'value'.
 *
 * Input Parameters:
 *   mask  - The bits to check
 *   value - The expected value of these bits
 *   polls - The number of polls, LFXO_POLL_US apart
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT otherwise.
 *
 ****************************************************************************/

static int efr32_lfxo_waitstatus(uint32_t mask, uint32_t value, int polls)
{
  while ((getreg32(EFR32_LFXO_STATUS) & mask) != value)
    {
      if (polls-- <= 0)
        {
          return -ETIMEDOUT;
        }

      up_udelay(LFXO_POLL_US);
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: efr32_lfxo_start
 *
 * Description:
 *   Start the LFXO with the 32.768 kHz crystal of the board, tuned by
 *   CONFIG_EFR32_LFXO_CTUNE and CONFIG_EFR32_LFXO_GAIN, and wait until it
 *   is ready (about 0.15 seconds).  The LFXO is then kept running.  Return
 *   at once if it already runs with these settings, because a software or
 *   watchdog reset does not stop it.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Zero (OK) on success; -ETIMEDOUT if the crystal does not start, and
 *   then the LFXO is off.
 *
 ****************************************************************************/

int efr32_lfxo_start(void)
{
  int ret;

  putreg32(CMU_CLKEN0_LFXO, EFR32_CMU_CLKEN0_SET);

  if ((getreg32(EFR32_LFXO_STATUS) & LFXO_STATUS_RDY) != 0 &&
      (getreg32(EFR32_LFXO_CTRL) & LFXO_CTRL_FORCEEN) != 0 &&
      getreg32(EFR32_LFXO_CFG) == LFXO_CFG_VALUE &&
      getreg32(EFR32_LFXO_CAL) == LFXO_CAL_VALUE)
    {
      return OK;
    }

  putreg32(LFXO_LOCK_LOCKKEY_UNLOCK, EFR32_LFXO_LOCK);

  /* The configuration must be written while the oscillator is forced off:
   * otherwise the write is a bus fault.
   */

  putreg32(LFXO_CTRL_DISONDEMAND, EFR32_LFXO_CTRL);
  ret = efr32_lfxo_waitstatus(LFXO_STATUS_ENS, 0, LFXO_STOP_POLLS);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(LFXO_CAL_VALUE, EFR32_LFXO_CAL);
  putreg32(LFXO_CFG_VALUE, EFR32_LFXO_CFG);

  putreg32(LFXO_CTRL_FORCEEN, EFR32_LFXO_CTRL);
  ret = efr32_lfxo_waitstatus(LFXO_STATUS_RDY, LFXO_STATUS_RDY,
                              LFXO_START_POLLS);
  if (ret < 0)
    {
      putreg32(LFXO_CTRL_DISONDEMAND, EFR32_LFXO_CTRL);
    }

  return ret;
}
