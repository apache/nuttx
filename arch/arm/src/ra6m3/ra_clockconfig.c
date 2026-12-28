/****************************************************************************
 * arch/arm/src/ra6m3/ra_clockconfig.c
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
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "ra_clockconfig.h"
#include "hardware/ra6m3_fcache.h"
#include "hardware/ra_system.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Option-setting defaults, using the FSP ra6m3/bsp_mcu_ofs_cfg.h values.
 * WDTSTRT takes the no-auto-start branch.
 *
 * These words are linked into the .rom_registers section, which the board
 * linker script places in code flash at offset 0x400.  The RA6M3 reads the
 * option setting from code flash at reset (OFS0 0x400, OFS1 0x404, Security
 * MPU bytes 0x408-0x43c), so these words are the boot-time option setting.
 */

#define RA_OFS0_IWDT                  (0xA001A001 | 1 << 1 | 3 << 2 | 15 << 4 | \
                                       3 << 8 | 3 << 10 | 1 << 12 | 1 << 14)
#define RA_OFS0_WDT                   (1 << 17 | 3 << 18 | 15 << 20 | 3 << 24 | \
                                       3 << 26 | 1 << 28 | 1 << 30)
#define RA_OFS0_VALUE                 (RA_OFS0_IWDT | RA_OFS0_WDT)

#define RA_OFS1_HOCOFRQ_OFFSET        (9)          /* OFS1.HOCOFRQx bit offset */
#  define RA_OFS1_HOCOFRQ_16MHZ       (0 << RA_OFS1_HOCOFRQ_OFFSET)
#  define RA_OFS1_HOCOFRQ_18MHZ       (1 << RA_OFS1_HOCOFRQ_OFFSET)
#  define RA_OFS1_HOCOFRQ_20MHZ       (2 << RA_OFS1_HOCOFRQ_OFFSET)

#define RA_OFS1_VALUE                 (0xFFFFF8F8 | (1 << 2) | (3) | (1 << 8) | \
                                       RA_OFS1_HOCOFRQ_20MHZ)

/* Wait-state configuration for the final ICLK (RA_ICLK_FREQUENCY from
 * board.h), following the FSP reference start-up thresholds and values.
 */

#define RA_ROM_ONE_WAIT_MAX_FREQ      (40000000UL) /* ICLK above this needs 1 ROM wait */
#define RA_ROM_TWO_WAIT_MAX_FREQ      (80000000UL) /* ICLK above this needs 2 ROM waits */
#  define RA_ROM_ONE_WAIT_CYCLES      (1)
#  define RA_ROM_TWO_WAIT_CYCLES      (2)

#define RA_SRAM_NO_WAIT_MAX_FREQ      (60000000UL) /* ICLK above this needs SRAM waits */
#  define RA_SRAM_WAIT_CYCLES         (0x0e)       /* wait-enable mask, all SRAM regions */
#  define RA_SRAM_PRCR_KEY            (0x78)       /* SRAMPRCR key code */
#  define RA_SRAM_UNLOCK              ((RA_SRAM_PRCR_KEY << R_SRAM_SRAMPRCR_KEY_SHIFT) | 0x1)
#  define RA_SRAM_LOCK                ((RA_SRAM_PRCR_KEY << R_SRAM_SRAMPRCR_KEY_SHIFT) | 0x0)

/* Main oscillator: 24 MHz crystal mode (mosel=0). */

#define RA_MOSC_MODRV0                (0)          /* drive value for XTAL >= 20 MHz */
#define RA_MOSC_MOSEL                 (0)          /* 0: resonator, 1: external clock */
#define RA_MOSC_AUTODRVEN             (0)          /* automatic drive control disabled */
#define RA_MOSC_STAB_WAIT             (9)          /* MOSCWTCR stabilization wait count */

#define RA_MOMCR_VALUE                ((RA_MOSC_AUTODRVEN << R_SYSTEM_MOMCR_AUTODRVEN_SHIFT) | \
                                       (RA_MOSC_MOSEL << R_SYSTEM_MOMCR_MOSEL_SHIFT) | \
                                       (RA_MOSC_MODRV0 << R_SYSTEM_MOMCR_MODRV0_SHIFT))

/* PLL: XTAL 24 MHz / 2 x 20 = 240 MHz PLL.  PLSRCSEL = 0 selects the main
 * oscillator.  FSP type-1 PLLCCR: PLLMUL field = 2 x mul - 1, PLIDIV field
 * holds the input divider code (1 = divide by 2).
 */

#define RA_PLL_MUL                    (20)         /* PLL multiplier */
#define RA_PLL_IDIV                   (1)          /* input divider code, divide by 2 */

#define RA_PLL_MUL_FIELD              ((RA_PLL_MUL << 1) - 1)
#define RA_PLLCCR_VALUE               (((RA_PLL_MUL_FIELD & R_SYSTEM_PLLCCR_PLLMUL_MASK) << \
                                       R_SYSTEM_PLLCCR_PLLMUL_SHIFT) | \
                                      (0 << R_SYSTEM_PLLCCR_PLSRCSEL_SHIFT) | \
                                      (RA_PLL_IDIV << R_SYSTEM_PLLCCR_PLIDIV_SHIFT))

/* PRCR write key: PRKEY in bits 15-8 (0xA5), PRC0 + PRC1 in bits 1-0.
 * Unlock opens clock generation and low power / module stop writes; 0xA5
 * alone is the lock value.
 */

#define RA_PRCR_UNLOCK               ((R_SYSTEM_PRCR_PRKEY_VALUE << R_SYSTEM_PRCR_PRKEY_SHIFT) | \
                                      R_SYSTEM_PRCR_PRC0 | R_SYSTEM_PRCR_PRC1)
#define RA_PRCR_LOCK                 (R_SYSTEM_PRCR_PRKEY_VALUE << R_SYSTEM_PRCR_PRKEY_SHIFT)

/****************************************************************************
 * Public Data
 ****************************************************************************/

const uint32_t option_settings[] __attribute__((section(".rom_registers")))
__attribute__((__used__)) =
{
  /* Option Function Select Register 0 */

  RA_OFS0_VALUE,

  /* Option Function Select Register 1 */

  RA_OFS1_VALUE,

  /* Security MPU option bytes, the 13-word SECMPU region (0x34 bytes at
   * offset 0x408), BSP_CFG_OPTION_SETTING_SECMPU defaults
   */

  0xfffffffc,
  0xffffffff,
  0xfffffffc,
  0xffffffff,
  0x001ffffc,
  0x001fffff,
  0x2007fffc,
  0x2007ffff,
  0x400dfffc,
  0x400dffff,
  0x400dfffc,
  0x400dffff,
  0xfffffcf0,
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_bsp_id_codes[] __attribute__((section(".id_code")))
__attribute__((__used__)) =
{
  IDCODE1, IDCODE2, IDCODE3, IDCODE4
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_fcache_enable
 *
 * Description:
 *   Enable the flash cache, as the FSP reference start-up code does
 *   (R_BSP_FlashCacheEnable()): invalidate it and wait for the
 *   invalidation to finish (RA6M3 User's Manual, Flash Memory chapter,
 *   "Operation") before enabling it.
 *
 ****************************************************************************/

static void ra_fcache_enable(void)
{
  putreg16(R_FCACHE_FCACHEIV_FCACHEIV, R_FCACHE_FCACHEIV);
  while ((getreg16(R_FCACHE_FCACHEIV) & R_FCACHE_FCACHEIV_FCACHEIV) != 0)
    {
    }

  putreg16(R_FCACHE_FCACHEE_FCACHEEN, R_FCACHE_FCACHEE);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ra_clockconfig
 *
 * Description:
 *   Called to initialize the RA.  This does whatever setup is needed to
 *   put the SoC in a usable state.  This includes the initialization of
 *   clocking using the settings in board.h.  The MCU starts from the MOCO;
 *   the sequence starts the main oscillator and the PLL, applies the wait
 *   states for the final ICLK, sets the dividers, and only then switches
 *   the system clock source to RA_CKSEL.
 *
 ****************************************************************************/

void ra_clockconfig(void)
{
  /* Unlock PRC0 (clock generation) and PRC1 (low power / module stop). */

  putreg16(RA_PRCR_UNLOCK, R_SYSTEM_PRCR);

  /* Set the ROM wait states for the final ICLK before the clock speeds up. */

#if (RA_ICLK_FREQUENCY > RA_ROM_ONE_WAIT_MAX_FREQ)
#  if (RA_ICLK_FREQUENCY > RA_ROM_TWO_WAIT_MAX_FREQ)
  putreg8(RA_ROM_TWO_WAIT_CYCLES, R_FCACHE_FLWT);
#  else
  putreg8(RA_ROM_ONE_WAIT_CYCLES, R_FCACHE_FLWT);
#  endif
#endif

  /* Start the main oscillator.  MOMCR and MOSCWTCR are only written while
   * the oscillator is stopped.
   */

  if ((getreg8(R_SYSTEM_MOSCCR) & R_SYSTEM_MOSCCR_MOSTP) != 0)
    {
      putreg8(RA_MOMCR_VALUE, R_SYSTEM_MOMCR);
      putreg8(RA_MOSC_STAB_WAIT, R_SYSTEM_MOSCWTCR);
    }

  putreg8(0, R_SYSTEM_MOSCCR);
  while ((getreg8(R_SYSTEM_OSCSF) & R_SYSTEM_OSCSF_MOSCSF) == 0)
    {
    }

  /* The PLL is stopped after reset, so its settings can be written. */

  putreg16(RA_PLLCCR_VALUE, R_SYSTEM_PLLCCR);
  putreg8(0, R_SYSTEM_PLLCR);

  while ((getreg8(R_SYSTEM_OSCSF) & R_SYSTEM_OSCSF_PLLSF) == 0)
    {
    }

  /* Write the dividers before switching the source. */

  modifyreg32(R_SYSTEM_SCKDIVCR,
              (R_SYSTEM_SCKDIVCR_FCK_MASK | R_SYSTEM_SCKDIVCR_ICK_MASK |
               R_SYSTEM_SCKDIVCR_PCKA_MASK | R_SYSTEM_SCKDIVCR_PCKB_MASK |
               R_SYSTEM_SCKDIVCR_PCKC_MASK | R_SYSTEM_SCKDIVCR_PCKD_MASK),
              (RA_FCK_DIV | RA_ICK_DIV | RA_PCKA_DIV | RA_PCKB_DIV |
               RA_PCKC_DIV | RA_PCKD_DIV));
  getreg32(R_SYSTEM_SCKDIVCR);

  /* SRAM wait states for the final ICLK.  As the FSP reference does in
   * bsp_clock_set_prechange(), set them before switching the source.
   */

#if (RA_ICLK_FREQUENCY > RA_SRAM_NO_WAIT_MAX_FREQ)
  putreg8(RA_SRAM_UNLOCK, R_SRAM_SRAMPRCR);
  putreg8(RA_SRAM_WAIT_CYCLES, R_SRAM_SRAMWTSC);
  putreg8(RA_SRAM_LOCK, R_SRAM_SRAMPRCR);
#endif

  modifyreg8(R_SYSTEM_SCKSCR, R_SYSTEM_SCKSCR_CKSEL_MASK, RA_CKSEL);
  getreg8(R_SYSTEM_SCKSCR);

  /* Enable the flash cache, after the clock switch completes (the FSP
   * reference re-enables it at the end of bsp_clock_init()).
   */

  ra_fcache_enable();

  /* Lock the protected registers again. */

  putreg16(RA_PRCR_LOCK, R_SYSTEM_PRCR);
}
