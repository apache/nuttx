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
 *   BOARD_SDRAM_FREQUENCY      SDCLK frequency in Hz, both devices
 *
 * for the device 0 (CONFIG_GD32H7_EXMC_SDRAM):
 *
 *   BOARD_SDRAM_SIZE           Size of the memory in bytes, a power of two
 *   BOARD_SDRAM_SDCTL          EXMC_SDCTL0 value (EXMC_SDCTL_*)
 *   BOARD_SDRAM_SDTCFG         EXMC_SDTCFG0 value (EXMC_SDTCFG_*)
 *   BOARD_SDRAM_MODEREG        Mode register of the memory
 *                              (SDRAM_MODEREG_*)
 *   BOARD_SDRAM_REFRESH_MS     Refresh period of all the rows in ms
 *   BOARD_SDRAM_REFRESH_ROWS   Number of rows refreshed in that period
 *   BOARD_SDRAM_GPIOS          Comma separated list of the GPIO_EXMC_* pins
 *
 * and for the device 1 (CONFIG_GD32H7_EXMC_SDRAM1) the same values named
 * BOARD_SDRAM1_*.  BOARD_SDRAM1_GPIOS lists SDCKE1 and SDNE1, and the bus
 * pins too when the device 0 is not used.
 *
 * The SDCLK divider, the burst read and the read pipe delay are common to
 * the two devices (EXMC_SDCTL_COMMON_MASK): they must be the same in
 * BOARD_SDRAM_SDCTL and BOARD_SDRAM1_SDCTL.  The row precharge, write
 * recovery and auto-refresh delays are common too
 * (EXMC_SDTCFG_COMMON_MASK): the controller gets the longer of the two.
 * The refresh interval is common: the controller gets the shorter one.
 */

#ifdef CONFIG_GD32H7_EXMC_SDRAM
#  if (BOARD_SDRAM_SIZE & (BOARD_SDRAM_SIZE - 1)) != 0
#    error "BOARD_SDRAM_SIZE must be a power of two"
#  endif

/* Interval between two refresh commands in SDCLK cycles, less the margin
 * of 20 cycles of the user manual (EXMC_SDARI).
 */

#  define SDRAM0_REFRESH_INTERVAL \
     (BOARD_SDRAM_FREQUENCY / 1000 * BOARD_SDRAM_REFRESH_MS / \
      BOARD_SDRAM_REFRESH_ROWS - 20)

#  if SDRAM0_REFRESH_INTERVAL < 41 || SDRAM0_REFRESH_INTERVAL > 8191
#    error "The SDRAM refresh interval does not fit in EXMC_SDARI"
#  endif
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
#  if (BOARD_SDRAM1_SIZE & (BOARD_SDRAM1_SIZE - 1)) != 0 || \
      BOARD_SDRAM1_SIZE > 0x10000000
#    error "BOARD_SDRAM1_SIZE must be a power of two, 256 MB at most"
#  endif

#  define SDRAM1_REFRESH_INTERVAL \
     (BOARD_SDRAM_FREQUENCY / 1000 * BOARD_SDRAM1_REFRESH_MS / \
      BOARD_SDRAM1_REFRESH_ROWS - 20)

#  if SDRAM1_REFRESH_INTERVAL < 41 || SDRAM1_REFRESH_INTERVAL > 8191
#    error "The SDRAM1 refresh interval does not fit in EXMC_SDARI"
#  endif
#endif

/* Register values and the devices that take the commands */

#if defined(CONFIG_GD32H7_EXMC_SDRAM) && defined(CONFIG_GD32H7_EXMC_SDRAM1)
#  if (BOARD_SDRAM_SDCTL & EXMC_SDCTL_COMMON_MASK) != \
      (BOARD_SDRAM1_SDCTL & EXMC_SDCTL_COMMON_MASK)
#    error "Common fields differ in BOARD_SDRAM_SDCTL and BOARD_SDRAM1_SDCTL"
#  endif

#  define SDRAM_SLOWER(m) \
     MAX(BOARD_SDRAM_SDTCFG & (m), BOARD_SDRAM1_SDTCFG & (m))

#  define SDRAM_SDCTL0    BOARD_SDRAM_SDCTL
#  define SDRAM_SDTCFG0   ((BOARD_SDRAM_SDTCFG & ~EXMC_SDTCFG_COMMON_MASK) | \
                           SDRAM_SLOWER(EXMC_SDTCFG_ARFD_MASK) | \
                           SDRAM_SLOWER(EXMC_SDTCFG_WRD_MASK) | \
                           SDRAM_SLOWER(EXMC_SDTCFG_RPD_MASK))
#  define SDRAM_DEVICES   (EXMC_SDCMD_DS0 | EXMC_SDCMD_DS1)
#  define SDRAM_REFRESH_INTERVAL \
     MIN(SDRAM0_REFRESH_INTERVAL, SDRAM1_REFRESH_INTERVAL)
#elif defined(CONFIG_GD32H7_EXMC_SDRAM)
#  define SDRAM_SDCTL0    BOARD_SDRAM_SDCTL
#  define SDRAM_SDTCFG0   BOARD_SDRAM_SDTCFG
#  define SDRAM_DEVICES   EXMC_SDCMD_DS0
#  define SDRAM_REFRESH_INTERVAL SDRAM0_REFRESH_INTERVAL
#else
#  define SDRAM_SDCTL0    (BOARD_SDRAM1_SDCTL & EXMC_SDCTL_COMMON_MASK)
#  define SDRAM_SDTCFG0   (BOARD_SDRAM1_SDTCFG & EXMC_SDTCFG_COMMON_MASK)
#  define SDRAM_DEVICES   EXMC_SDCMD_DS1
#  define SDRAM_REFRESH_INTERVAL SDRAM1_REFRESH_INTERVAL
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
#ifdef CONFIG_GD32H7_EXMC_SDRAM
  BOARD_SDRAM_GPIOS,
#endif
#ifdef CONFIG_GD32H7_EXMC_SDRAM1
  BOARD_SDRAM1_GPIOS,
#endif
};

#ifdef CONFIG_GD32H7_EXMC_SDRAM
static bool g_sdram_ready;
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
static bool g_sdram1_ready;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_sdram_command
 *
 * Description:
 *   Send a command to the SDRAM devices selected by EXMC_SDCMD_DS0 and
 *   EXMC_SDCMD_DS1 in the command, once the controller is ready.
 *
 ****************************************************************************/

static int gd32h7_sdram_command(uint32_t command)
{
  uint32_t timeout;

  for (timeout = 0; timeout < SDRAM_READY_TIMEOUT; timeout++)
    {
      if ((getreg32(GD32H7_EXMC_SDSTAT) & EXMC_SDSTAT_NRDY) == 0)
        {
          putreg32(command, GD32H7_EXMC_SDCMD);
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: gd32h7_sdram_check
 *
 * Description:
 *   Check that the first and the last word of a device keep two different
 *   values.  This finds a memory that does not answer or that is smaller
 *   than its size in board.h; it is not a memory test.  The caches and the
 *   MPU are still off here.
 *
 ****************************************************************************/

static int gd32h7_sdram_check(uintptr_t base, uint32_t size)
{
  uintptr_t first = base;
  uintptr_t last = base + size - sizeof(uint32_t);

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

  /* The registers of the device 0 hold the common fields, so they are
   * written even when only the device 1 is used.
   */

  putreg32(SDRAM_SDCTL0, GD32H7_EXMC_SDCTL0);
  putreg32(SDRAM_SDTCFG0, GD32H7_EXMC_SDTCFG0);
#ifdef CONFIG_GD32H7_EXMC_SDRAM1
  putreg32(BOARD_SDRAM1_SDCTL & ~EXMC_SDCTL_COMMON_MASK,
           GD32H7_EXMC_SDCTL1);
  putreg32(BOARD_SDRAM1_SDTCFG & ~EXMC_SDTCFG_COMMON_MASK,
           GD32H7_EXMC_SDTCFG1);
#endif

  /* JEDEC initialization sequence: clock, precharge, refresh, mode.  The
   * mode register is loaded in each device on its own.
   */

  ret = gd32h7_sdram_command(EXMC_SDCMD_CLKEN | SDRAM_DEVICES);
  if (ret < 0)
    {
      return ret;
    }

  up_udelay(SDRAM_POWERUP_DELAY_US);

  ret = gd32h7_sdram_command(EXMC_SDCMD_PRECHARGE_ALL | SDRAM_DEVICES);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32h7_sdram_command(EXMC_SDCMD_AUTOREFRESH | SDRAM_DEVICES |
                             EXMC_SDCMD_NARF(SDRAM_INIT_REFRESHES));
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_GD32H7_EXMC_SDRAM
  ret = gd32h7_sdram_command(EXMC_SDCMD_LOAD_MODE | EXMC_SDCMD_DS0 |
                             EXMC_SDCMD_MRC(BOARD_SDRAM_MODEREG));
  if (ret < 0)
    {
      return ret;
    }
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
  ret = gd32h7_sdram_command(EXMC_SDCMD_LOAD_MODE | EXMC_SDCMD_DS1 |
                             EXMC_SDCMD_MRC(BOARD_SDRAM1_MODEREG));
  if (ret < 0)
    {
      return ret;
    }
#endif

  putreg32(SDRAM_REFRESH_INTERVAL << EXMC_SDARI_ARINTV_SHIFT,
           GD32H7_EXMC_SDARI);

  /* Check each device on its own */

#ifdef CONFIG_GD32H7_EXMC_SDRAM
  g_sdram_ready = gd32h7_sdram_check(GD32H7_SDRAM0_BASE,
                                     BOARD_SDRAM_SIZE) == OK;
  if (!g_sdram_ready)
    {
      ret = -ENODEV;
    }
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
  g_sdram1_ready = gd32h7_sdram_check(GD32H7_SDRAM1_BASE,
                                      BOARD_SDRAM1_SIZE) == OK;
  if (!g_sdram1_ready)
    {
      ret = -ENODEV;
    }
#endif

  return ret;
}

#ifdef CONFIG_GD32H7_EXMC_SDRAM
/****************************************************************************
 * Name: gd32h7_sdram_ready
 ****************************************************************************/

bool gd32h7_sdram_ready(void)
{
  return g_sdram_ready;
}
#endif

#ifdef CONFIG_GD32H7_EXMC_SDRAM1
/****************************************************************************
 * Name: gd32h7_sdram1_ready
 ****************************************************************************/

bool gd32h7_sdram1_ready(void)
{
  return g_sdram1_ready;
}
#endif
