/****************************************************************************
 * arch/arm/src/n32h7/n32_bkpreg.c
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

#include <assert.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include "arm_internal.h"
#include "n32_bkpreg.h"
#include "n32_pwr.h"
#include "hardware/n32h76x_memorymap.h"
#include "hardware/n32h76x_rcc.h"

#ifdef CONFIG_N32H7_BKPREG

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RTC write protection register and the first of the backup registers */

#define RTC_WRP       (N32_RTC_BASE + 0x24)
#define RTC_BKP(reg)  (N32_RTC_BASE + 0x50 + 4 * ((reg) - 1))

/* The two keys written in turn to release the write protection */

#define RTC_WRP_KEY1  0xca
#define RTC_WRP_KEY2  0x53

/* Waiting for a write to land: milliseconds x 10 steps */

#define WRITE_WAIT_MS 5

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bus_clock
 *
 * Description:
 *   The registers are reached through the bus clock of the RTC, which is off
 *   unless the RTC driver asked for it.
 *
 ****************************************************************************/

static void bus_clock(void)
{
  modifyreg32(N32_RCC_APB5EN2, 0, RCC_APB5EN2_M7RTCPCLKEN);

  /* The enable is effective once it has been read back */

  (void)getreg32(N32_RCC_APB5EN2);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_bkpreg_read
 *
 * Description:
 *   Read one of the backup registers of the RTC.
 *
 * Input Parameters:
 *   reg - the register, 1 .. N32_BKPREG_COUNT
 *
 * Returned Value:
 *   The value kept in the register.
 *
 ****************************************************************************/

uint32_t n32_bkpreg_read(unsigned reg)
{
  DEBUGASSERT(reg >= 1 && reg <= N32_BKPREG_COUNT);
  bus_clock();
  return getreg32(RTC_BKP(reg));
}

/****************************************************************************
 * Name: n32_bkpreg_write
 *
 * Description:
 *   Write one of the backup registers of the RTC.  The register keeps the
 *   value until the power is lost.  Returns once the value is in the
 *   register, so that a reset right after the call does not cut the write.
 *
 * Input Parameters:
 *   reg   - the register, 1 .. N32_BKPREG_COUNT
 *   value - what to keep there
 *
 ****************************************************************************/

void n32_bkpreg_write(unsigned reg, uint32_t value)
{
  irqstate_t flags;
  int wait = WRITE_WAIT_MS;

  DEBUGASSERT(reg >= 1 && reg <= N32_BKPREG_COUNT);
  bus_clock();

  flags = enter_critical_section();

  /* The backup domain and the RTC registers are write protected after a
   * power-up; the write protection is engaged again by any other key
   */

  n32_pwr_enablebkp(true);
  putreg32(RTC_WRP_KEY1, RTC_WRP);
  putreg32(RTC_WRP_KEY2, RTC_WRP);

  putreg32(value, RTC_BKP(reg));

  /* The reset that follows the call may come at once: wait until the value
   * is in the register
   */

  while (getreg32(RTC_BKP(reg)) != value && wait-- > 0)
    {
      up_udelay(1000);
    }

  putreg32(0xff, RTC_WRP);
  n32_pwr_enablebkp(false);

  leave_critical_section(flags);
}

#endif /* CONFIG_N32H7_BKPREG */
