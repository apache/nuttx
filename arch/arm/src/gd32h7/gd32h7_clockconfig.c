/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_clockconfig.c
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

#include <stdint.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "chip.h"
#include "hardware/gd32h7_fmc.h"
#include "hardware/gd32h7_memorymap.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_syscfg.h"
#include "gd32h7_clockconfig.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The board.h file provides:
 *
 *   BOARD_HXTAL_FREQUENCY   HXTAL crystal frequency (4-50 MHz)
 *   BOARD_HXTAL_BYPASS      (optional) HXTAL is an external clock
 *   BOARD_PLL0_PSC          PLL0 input prescaler (1-63)
 *   BOARD_PLL0_N            PLL0 VCO multiplier (9-512)
 *   BOARD_PLL0_P/Q/R        PLL0 output dividers (1-128)
 *   BOARD_PLL1_PSC/N/P/Q/R  (optional) the same for PLL1, which then runs
 *                           with its three outputs enabled
 *   BOARD_PLL2_PSC/N/P/Q/R  (optional) the same for PLL2
 *   BOARD_AHB_PSC           RCU_CFG0_AHBPSC_DIVn
 *   BOARD_APB1..4_PSC       RCU_APBPSC_DIVn
 *   BOARD_SYSCLK_FREQUENCY  CK_SYS = PLL0P
 *   BOARD_HCLK_FREQUENCY    AHB clock
 *   BOARD_PCLK1..4_FREQUENCY APB clocks
 *
 * The limits are the ones of the user manual (RCU_PLL0 and RCU_PLLALL) and
 * of the clock tree of the datasheet.  Both lines have the same ones, except
 * for the range of the wide VCO and the maximum clocks (GD32H7_SYSCLK_MAX
 * and the bus limits that follow from it, in chip.h).
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define PLL_VCO_MIN     100000000
#  define PLL_VCO_MAX     850000000
#else
#  define PLL_VCO_MIN     192000000
#  define PLL_VCO_MAX     836000000
#endif

#define PLL0_VCOSRC_FREQ  (BOARD_HXTAL_FREQUENCY / BOARD_PLL0_PSC)
#define PLL0_VCO_FREQ     (PLL0_VCOSRC_FREQ * BOARD_PLL0_N)

/* Only the wide VCO is used, with an input of 2-16 MHz */

#if PLL0_VCOSRC_FREQ < 2000000 || PLL0_VCOSRC_FREQ > 16000000
#  error "PLL0 input frequency out of the 2-16 MHz range of the wide VCO"
#elif PLL0_VCOSRC_FREQ < 4000000
#  define PLL0_RNG RCU_PLLALL_PLL0RNG_2M_4M
#elif PLL0_VCOSRC_FREQ < 8000000
#  define PLL0_RNG RCU_PLLALL_PLL0RNG_4M_8M
#else
#  define PLL0_RNG RCU_PLLALL_PLL0RNG_8M_16M
#endif

#if PLL0_VCO_FREQ < PLL_VCO_MIN || PLL0_VCO_FREQ > PLL_VCO_MAX
#  error "PLL0 VCO frequency out of range"
#endif

#if BOARD_PLL0_N < 9 || BOARD_PLL0_N > 512
#  error "BOARD_PLL0_N out of range"
#endif

#if PLL0_VCO_FREQ / BOARD_PLL0_P != BOARD_SYSCLK_FREQUENCY
#  error "BOARD_SYSCLK_FREQUENCY does not match the PLL0 settings"
#endif

#if BOARD_SYSCLK_FREQUENCY > GD32H7_SYSCLK_MAX
#  error "CK_SYS above the maximum of the chip"
#endif

#if BOARD_HCLK_FREQUENCY > GD32H7_HCLK_MAX
#  error "AHB clock above the maximum of the chip"
#endif

#if BOARD_PCLK1_FREQUENCY > GD32H7_PCLK_MAX || \
    BOARD_PCLK3_FREQUENCY > GD32H7_PCLK_MAX || \
    BOARD_PCLK4_FREQUENCY > GD32H7_PCLK_MAX
#  error "APB1, APB3 or APB4 clock above the maximum of the chip"
#endif

#if BOARD_PCLK2_FREQUENCY > GD32H7_PCLK2_MAX
#  error "APB2 clock above the maximum of the chip"
#endif

#ifdef BOARD_PLL1_PSC
#  define PLL1_VCOSRC_FREQ  (BOARD_HXTAL_FREQUENCY / BOARD_PLL1_PSC)
#  define PLL1_VCO_FREQ     (PLL1_VCOSRC_FREQ * BOARD_PLL1_N)

#  if PLL1_VCOSRC_FREQ < 2000000 || PLL1_VCOSRC_FREQ > 16000000
#    error "PLL1 input frequency out of the 2-16 MHz range of the wide VCO"
#  elif PLL1_VCOSRC_FREQ < 4000000
#    define PLL1_RNG RCU_PLLALL_PLL1RNG_2M_4M
#  elif PLL1_VCOSRC_FREQ < 8000000
#    define PLL1_RNG RCU_PLLALL_PLL1RNG_4M_8M
#  else
#    define PLL1_RNG RCU_PLLALL_PLL1RNG_8M_16M
#  endif

#  if PLL1_VCO_FREQ < PLL_VCO_MIN || PLL1_VCO_FREQ > PLL_VCO_MAX
#    error "PLL1 VCO frequency out of range"
#  endif

#  if BOARD_PLL1_N < 9 || BOARD_PLL1_N > 512
#    error "BOARD_PLL1_N out of range"
#  endif

#  define RCU_PLL1_FIELDS \
  (RCU_PLL1_PLL1PSC_MASK | RCU_PLL1_PLL1N_MASK | RCU_PLL1_PLL1P_MASK | \
   RCU_PLL1_PLL1R_MASK)

#  define RCU_PLL1_VALUE \
  ((BOARD_PLL1_PSC << RCU_PLL1_PLL1PSC_SHIFT) | \
   ((BOARD_PLL1_N - 1) << RCU_PLL1_PLL1N_SHIFT) | \
   ((BOARD_PLL1_P - 1) << RCU_PLL1_PLL1P_SHIFT) | \
   ((BOARD_PLL1_R - 1) << RCU_PLL1_PLL1R_SHIFT))
#endif

#ifdef BOARD_PLL2_PSC
#  define PLL2_VCOSRC_FREQ  (BOARD_HXTAL_FREQUENCY / BOARD_PLL2_PSC)
#  define PLL2_VCO_FREQ     (PLL2_VCOSRC_FREQ * BOARD_PLL2_N)

#  if PLL2_VCOSRC_FREQ < 2000000 || PLL2_VCOSRC_FREQ > 16000000
#    error "PLL2 input frequency out of the 2-16 MHz range of the wide VCO"
#  elif PLL2_VCOSRC_FREQ < 4000000
#    define PLL2_RNG RCU_PLLALL_PLL2RNG_2M_4M
#  elif PLL2_VCOSRC_FREQ < 8000000
#    define PLL2_RNG RCU_PLLALL_PLL2RNG_4M_8M
#  else
#    define PLL2_RNG RCU_PLLALL_PLL2RNG_8M_16M
#  endif

#  if PLL2_VCO_FREQ < PLL_VCO_MIN || PLL2_VCO_FREQ > PLL_VCO_MAX
#    error "PLL2 VCO frequency out of range"
#  endif

#  if BOARD_PLL2_N < 9 || BOARD_PLL2_N > 512
#    error "BOARD_PLL2_N out of range"
#  endif

#  define RCU_PLL2_FIELDS \
  (RCU_PLL2_PLL2PSC_MASK | RCU_PLL2_PLL2N_MASK | RCU_PLL2_PLL2P_MASK | \
   RCU_PLL2_PLL2R_MASK)

#  define RCU_PLL2_VALUE \
  ((BOARD_PLL2_PSC << RCU_PLL2_PLL2PSC_SHIFT) | \
   ((BOARD_PLL2_N - 1) << RCU_PLL2_PLL2N_SHIFT) | \
   ((BOARD_PLL2_P - 1) << RCU_PLL2_PLL2P_SHIFT) | \
   ((BOARD_PLL2_R - 1) << RCU_PLL2_PLL2R_SHIFT))
#endif

/* Above fTWW = 350 MHz (DS759) the ITCM and DTCM of the GD32H73x/75x need
 * one wait state.  The GD32H77x/78x has no such setting.
 */

#if defined(CONFIG_GD32H7_HAVE_TCM_WAITSTATE) && \
    BOARD_SYSCLK_FREQUENCY > 350000000
#  define TCM_NEEDS_WAITSTATE 1
#endif

/* Wait states of the CNVM of the GD32H77x/78x.  They depend on the AHB
 * clock: the vendor library uses 1 up to 64 MHz, 3 at 200 MHz, 4 at 240 MHz,
 * 5 at 300 MHz, 6 at 350 MHz and 7 at 375 MHz, that is one per 50 MHz and at
 * least 1.  The flash controller of the GD32H73x/75x has no wait states.
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  if BOARD_HCLK_FREQUENCY > 100000000
#    define NVMC_WAITSTATES ((BOARD_HCLK_FREQUENCY - 1) / 50000000)
#  else
#    define NVMC_WAITSTATES 1
#  endif
#endif

#define RCU_PLL0_FIELDS \
  (RCU_PLL0_PLL0PSC_MASK | RCU_PLL0_PLL0N_MASK | RCU_PLL0_PLL0P_MASK | \
   RCU_PLL0_PLL0R_MASK | RCU_PLL0_PLLSTBSRC)

#define RCU_PLL0_VALUE \
  ((BOARD_PLL0_PSC << RCU_PLL0_PLL0PSC_SHIFT) | \
   ((BOARD_PLL0_N - 1) << RCU_PLL0_PLL0N_SHIFT) | \
   ((BOARD_PLL0_P - 1) << RCU_PLL0_PLL0P_SHIFT) | \
   ((BOARD_PLL0_R - 1) << RCU_PLL0_PLL0R_SHIFT))

#define RCU_CFG0_PSC_FIELDS \
  (RCU_CFG0_AHBPSC_MASK | RCU_CFG0_APB1PSC_MASK | RCU_CFG0_APB2PSC_MASK | \
   RCU_CFG0_APB3PSC_MASK | RCU_CFG0_APB4PSC_MASK)

#define RCU_CFG0_PSC_VALUE \
  (BOARD_AHB_PSC | \
   (BOARD_APB1_PSC << RCU_CFG0_APB1PSC_SHIFT) | \
   (BOARD_APB2_PSC << RCU_CFG0_APB2PSC_SHIFT) | \
   (BOARD_APB3_PSC << RCU_CFG0_APB3PSC_SHIFT) | \
   (BOARD_APB4_PSC << RCU_CFG0_APB4PSC_SHIFT))

/* HXTAL start-up: the loop bound of the vendor library */

#define HXTAL_STARTUP_TIMEOUT 0xffff

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_clockconfig
 ****************************************************************************/

void gd32h7_clockconfig(void)
{
  uint32_t timeout;

  /* Run from IRC64M while PLL0 is reprogrammed: the PLL0 fields can only
   * be written with PLL0 disabled.  This matters when a boot loader or a
   * debugger left PLL0 running.
   */

  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_IRC64MEN);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_IRC64MSTB) == 0)
    {
    }

  modifyreg32(GD32H7_RCU_CFG0, RCU_CFG0_SCS_MASK, RCU_CFG0_SCS_IRC64MDIV);
  while ((getreg32(GD32H7_RCU_CFG0) & RCU_CFG0_SCSS_MASK) !=
         RCU_CFG0_SCSS_IRC64MDIV)
    {
    }

  modifyreg32(GD32H7_RCU_CTL, RCU_CTL_PLL0EN, 0);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL0STB) != 0)
    {
    }

  /* Enable HXTAL and wait for it */

#ifdef BOARD_HXTAL_BYPASS
  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_HXTALBPS);
#else
  modifyreg32(GD32H7_RCU_CTL, RCU_CTL_HXTALBPS, 0);
#endif
  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_HXTALEN);

  for (timeout = 0; timeout < HXTAL_STARTUP_TIMEOUT; timeout++)
    {
      if ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_HXTALSTB) != 0)
        {
          break;
        }
    }

  if ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_HXTALSTB) == 0)
    {
      /* No crystal: stop here, as the vendor library does.  Every clock
       * of board.h would be wrong on IRC64M.
       */

      for (; ; )
        {
        }
    }

  modifyreg32(GD32H7_RCU_APB4EN, 0, RCU_APB4EN_SYSCFGEN);

#ifdef CONFIG_GD32H7_GD32H77X_78X
  /* Flash wait states before the AHB clock is raised */

  modifyreg32(GD32H7_NVMC_PERFCTL, NVMC_PERFCTL_WSCNT_MASK,
              NVMC_WAITSTATES << NVMC_PERFCTL_WSCNT_SHIFT);
  while ((getreg32(GD32H7_NVMC_PERFCTL) & NVMC_PERFCTL_WSCNT_MASK) !=
         (NVMC_WAITSTATES << NVMC_PERFCTL_WSCNT_SHIFT))
    {
    }
#endif

#ifdef CONFIG_GD32H7_HAVE_TCM_WAITSTATE
  /* TCM wait state before the clock goes above fTWW */

#  ifdef TCM_NEEDS_WAITSTATE
  modifyreg32(GD32H7_SYSCFG_SRAMCFG1, 0, SYSCFG_SRAMCFG1_TCM_WAITSTATE);
#  else
  modifyreg32(GD32H7_SYSCFG_SRAMCFG1, SYSCFG_SRAMCFG1_TCM_WAITSTATE, 0);
#  endif
#endif

  /* Bus prescalers */

  modifyreg32(GD32H7_RCU_CFG0, RCU_CFG0_PSC_FIELDS, RCU_CFG0_PSC_VALUE);

  /* PLL0 from HXTAL, wide VCO */

  modifyreg32(GD32H7_RCU_PLLALL,
              RCU_PLLALL_PLLSEL_MASK | RCU_PLLALL_PLL0VCOSEL |
              RCU_PLLALL_PLL0RNG_MASK,
              RCU_PLLALL_PLLSEL_HXTAL | PLL0_RNG);

  modifyreg32(GD32H7_RCU_PLL0, RCU_PLL0_FIELDS, RCU_PLL0_VALUE);
  modifyreg32(GD32H7_RCU_PLLADDCTL, RCU_PLLADDCTL_PLL0Q_MASK,
              (BOARD_PLL0_Q - 1) << RCU_PLLADDCTL_PLL0Q_SHIFT);
  modifyreg32(GD32H7_RCU_PLLADDCTL, 0,
              RCU_PLLADDCTL_PLL0PEN | RCU_PLLADDCTL_PLL0QEN |
              RCU_PLLADDCTL_PLL0REN);

  /* Enable PLL0 and wait for the lock */

  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_PLL0EN);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL0STB) == 0)
    {
    }

#ifdef BOARD_PLL1_PSC
  /* PLL1 from the same source, wide VCO.  Its fields can only be written
   * with PLL1 disabled.
   */

  modifyreg32(GD32H7_RCU_CTL, RCU_CTL_PLL1EN, 0);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL1STB) != 0)
    {
    }

  modifyreg32(GD32H7_RCU_PLLALL,
              RCU_PLLALL_PLL1VCOSEL | RCU_PLLALL_PLL1RNG_MASK, PLL1_RNG);
  modifyreg32(GD32H7_RCU_PLL1, RCU_PLL1_FIELDS, RCU_PLL1_VALUE);
  modifyreg32(GD32H7_RCU_PLLADDCTL, RCU_PLLADDCTL_PLL1Q_MASK,
              (BOARD_PLL1_Q - 1) << RCU_PLLADDCTL_PLL1Q_SHIFT);
  modifyreg32(GD32H7_RCU_PLLADDCTL, 0,
              RCU_PLLADDCTL_PLL1PEN | RCU_PLLADDCTL_PLL1QEN |
              RCU_PLLADDCTL_PLL1REN);

  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_PLL1EN);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL1STB) == 0)
    {
    }

#endif

#ifdef BOARD_PLL2_PSC
  /* PLL2 from the same source, wide VCO.  Its fields can only be written
   * with PLL2 disabled.
   */

  modifyreg32(GD32H7_RCU_CTL, RCU_CTL_PLL2EN, 0);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL2STB) != 0)
    {
    }

  modifyreg32(GD32H7_RCU_PLLALL,
              RCU_PLLALL_PLL2VCOSEL | RCU_PLLALL_PLL2RNG_MASK, PLL2_RNG);
  modifyreg32(GD32H7_RCU_PLL2, RCU_PLL2_FIELDS, RCU_PLL2_VALUE);
  modifyreg32(GD32H7_RCU_PLLADDCTL, RCU_PLLADDCTL_PLL2Q_MASK,
              (BOARD_PLL2_Q - 1) << RCU_PLLADDCTL_PLL2Q_SHIFT);
  modifyreg32(GD32H7_RCU_PLLADDCTL, 0,
              RCU_PLLADDCTL_PLL2PEN | RCU_PLLADDCTL_PLL2QEN |
              RCU_PLLADDCTL_PLL2REN);

  modifyreg32(GD32H7_RCU_CTL, 0, RCU_CTL_PLL2EN);
  while ((getreg32(GD32H7_RCU_CTL) & RCU_CTL_PLL2STB) == 0)
    {
    }

#endif
  /* Switch the system clock to PLL0P */

  modifyreg32(GD32H7_RCU_CFG0, RCU_CFG0_SCS_MASK, RCU_CFG0_SCS_PLL0P);
  while ((getreg32(GD32H7_RCU_CFG0) & RCU_CFG0_SCSS_MASK) !=
         RCU_CFG0_SCSS_PLL0P)
    {
    }
}
