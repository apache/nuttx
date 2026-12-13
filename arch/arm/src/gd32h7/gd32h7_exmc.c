/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_exmc.c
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

#include <sys/param.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/gd32h7_exmc.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_pinmap.h"
#include "hardware/gd32h7_rcu.h"
#include "gd32h7_exmc.h"
#include "gd32h7_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file provides:
 *
 *   BOARD_EXMC_CLKSEL          RCU_CFG4.EXMCSEL: 0 CK_AHB, 1 CK_PLL0Q,
 *                              2 CK_PLL1R, 3 CK_PER
 *   BOARD_SDRAM_FREQUENCY      SDCLK frequency in Hz
 *   BOARD_SDRAM_SIZE           Size of the memory in bytes, a power of two
 *   BOARD_SDRAM_SDCTL          EXMC_SDCTL0 value (EXMC_SDCTL_*)
 *   BOARD_SDRAM_SDTCFG         EXMC_SDTCFG0 value (EXMC_SDTCFG_*)
 *   BOARD_SDRAM_MODEREG        Mode register of the memory
 *                              (SDRAM_MODEREG_*)
 *   BOARD_SDRAM_REFRESH_MS     Refresh period of all the rows in ms
 *   BOARD_SDRAM_REFRESH_ROWS   Number of rows refreshed in that period
 *   BOARD_SDRAM_GPIOS          Comma separated list of the GPIO_EXMC_* pins
 */

#if (BOARD_SDRAM_SIZE & (BOARD_SDRAM_SIZE - 1)) != 0
#  error "BOARD_SDRAM_SIZE must be a power of two"
#endif

/* Interval between two refresh commands in SDCLK cycles, less the margin
 * of 20 cycles of the user manual (EXMC_SDARI).
 */

#define SDRAM_REFRESH_INTERVAL \
  (BOARD_SDRAM_FREQUENCY / 1000 * BOARD_SDRAM_REFRESH_MS / \
   BOARD_SDRAM_REFRESH_ROWS - 20)

#if SDRAM_REFRESH_INTERVAL < 41 || SDRAM_REFRESH_INTERVAL > 8191
#  error "The SDRAM refresh interval does not fit in EXMC_SDARI"
#endif

/* Number of refresh cycles of the initialization sequence (JEDEC: 8) and
 * time from the clock enable to the first command (200 us at most in the
 * usual SDR memories).
 */

#define SDRAM_INIT_REFRESHES    8
#define SDRAM_POWERUP_DELAY_US  200

/* Iterations to wait until the controller takes a command */

#define SDRAM_READY_TIMEOUT     0xffff

/* Patterns of the check of the memory */

#define SDRAM_PATTERN0          0x5aa5f00f
#define SDRAM_PATTERN1          0xa55a0ff0

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_sdram_gpios[] =
{
  BOARD_SDRAM_GPIOS
};

static bool g_sdram_ready;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_sdram_command
 *
 * Description:
 *   Send a command to the SDRAM device 0 once the controller is ready.
 *
 ****************************************************************************/

static int gd32h7_sdram_command(uint32_t command)
{
  uint32_t timeout;

  for (timeout = 0; timeout < SDRAM_READY_TIMEOUT; timeout++)
    {
      if ((getreg32(GD32H7_EXMC_SDSTAT) & EXMC_SDSTAT_NRDY) == 0)
        {
          putreg32(command | EXMC_SDCMD_DS0, GD32H7_EXMC_SDCMD);
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32h7_sdram_check
 *
 * Description:
 *   Check that the first and the last word keep two different values.  This
 *   finds a memory that does not answer or that is smaller than
 *   BOARD_SDRAM_SIZE; it is not a memory test.  The caches and the MPU are
 *   still off here.
 *
 ****************************************************************************/

static int gd32h7_sdram_check(void)
{
  uintptr_t first = GD32H7_SDRAM0_BASE;
  uintptr_t last = GD32H7_SDRAM0_BASE + BOARD_SDRAM_SIZE - sizeof(uint32_t);

  putreg32(SDRAM_PATTERN0, first);
  putreg32(SDRAM_PATTERN1, last);
  UP_DSB();

  if (getreg32(first) != SDRAM_PATTERN0 || getreg32(last) != SDRAM_PATTERN1)
    {
      return -ENODEV;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_sdraminitialize
 ****************************************************************************/

int gd32h7_sdraminitialize(void)
{
  unsigned int i;
  int ret;

  for (i = 0; i < nitems(g_sdram_gpios); i++)
    {
      gd32_gpio_config(g_sdram_gpios[i]);
    }

  /* Select the kernel clock with the EXMC stopped, then enable and reset
   * the EXMC.
   */

  modifyreg32(GD32H7_RCU_AHB3EN, RCU_AHB3EN_EXMCEN, 0);
  modifyreg32(GD32H7_RCU_CFG4, RCU_CFG4_EXMCSEL_MASK,
              BOARD_EXMC_CLKSEL << RCU_CFG4_EXMCSEL_SHIFT);
  modifyreg32(GD32H7_RCU_AHB3EN, 0, RCU_AHB3EN_EXMCEN);
  modifyreg32(GD32H7_RCU_AHB3RST, 0, RCU_AHB3RST_EXMCRST);
  modifyreg32(GD32H7_RCU_AHB3RST, RCU_AHB3RST_EXMCRST, 0);

  putreg32(BOARD_SDRAM_SDCTL, GD32H7_EXMC_SDCTL0);
  putreg32(BOARD_SDRAM_SDTCFG, GD32H7_EXMC_SDTCFG0);

  /* JEDEC initialization sequence: clock, precharge, refresh, mode */

  ret = gd32h7_sdram_command(EXMC_SDCMD_CLKEN);
  if (ret < 0)
    {
      return ret;
    }

  up_udelay(SDRAM_POWERUP_DELAY_US);

  ret = gd32h7_sdram_command(EXMC_SDCMD_PRECHARGE_ALL);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32h7_sdram_command(EXMC_SDCMD_AUTOREFRESH |
                             EXMC_SDCMD_NARF(SDRAM_INIT_REFRESHES));
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32h7_sdram_command(EXMC_SDCMD_LOAD_MODE |
                             EXMC_SDCMD_MRC(BOARD_SDRAM_MODEREG));
  if (ret < 0)
    {
      return ret;
    }

  putreg32(SDRAM_REFRESH_INTERVAL << EXMC_SDARI_ARINTV_SHIFT,
           GD32H7_EXMC_SDARI);

  ret = gd32h7_sdram_check();
  g_sdram_ready = (ret == OK);
  return ret;
}

/****************************************************************************
 * Name: gd32h7_sdram_ready
 ****************************************************************************/

bool gd32h7_sdram_ready(void)
{
  return g_sdram_ready;
}
