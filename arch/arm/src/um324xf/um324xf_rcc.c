/****************************************************************************
 * arch/arm/src/um324xf/um324xf_rcc.c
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
#include <stdbool.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "um324xf_rcc.h"
#include "hardware/um324xf_efc.h"
#include "hardware/um324xf_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define UM324XF_RCH_FREQ        48000000ul
#define UM324XF_RCL_FREQ        32000ul
#define UM324XF_XTL_FREQ        32768ul
#define UM324XF_XTH_TIMEOUT     300000ul
#define UM324XF_PLL_TIMEOUT     300000ul

#ifndef BOARD_XTAL_FREQUENCY
#  define BOARD_XTAL_FREQUENCY  8000000ul
#endif

#ifndef BOARD_PLL0_DM
#  define BOARD_PLL0_DM         8ul
#endif

#ifndef BOARD_PLL0_DN
#  define BOARD_PLL0_DN         336ul
#endif

#ifndef BOARD_PLL0_DP
#  define BOARD_PLL0_DP         1ul
#endif

/* Fallback RCH/2 (24 MHz) -> PLL0 336 MHz */

#define FALLBACK_PLL0_DM        24ul
#define FALLBACK_PLL0_DN        336ul
#define FALLBACK_PLL0_DP        1ul

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint8_t g_bus_presc_shift[16] =
{
  0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void um324xf_cache_enable_block(uintptr_t base, bool prefetch)
{
  uint32_t ctrl = CACHE_CTRL_EN;
  uint32_t timeout = 10000ul;

  putreg32(0, base + UM324XF_CACHE_CTRL_OFFSET);
  while (((getreg32(base + UM324XF_CACHE_STATUS_OFFSET) &
           CACHE_STATUS_MASK) != CACHE_STATUS_OFF) && (--timeout > 0))
    {
    }

  if (prefetch)
    {
      ctrl |= CACHE_CTRL_PREFETCH;
      putreg32(CACHE_CTRL_PREFETCH, base + UM324XF_CACHE_CTRL_OFFSET);
    }

  putreg32(ctrl, base + UM324XF_CACHE_CTRL_OFFSET);
  timeout = 10000ul;
  while (((getreg32(base + UM324XF_CACHE_STATUS_OFFSET) &
           CACHE_STATUS_MASK) != CACHE_STATUS_ON) && (--timeout > 0))
    {
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void um324xf_icache_restart(void)
{
  um324xf_cache_enable_block(UM324XF_ICACHE_BASE, true);
  __asm__ __volatile__ ("dsb\nisb" ::: "memory");
}

void um324xf_dcache_restart(void)
{
  um324xf_cache_enable_block(UM324XF_DCACHE_BASE, false);
  __asm__ __volatile__ ("dsb" ::: "memory");
}

void um324xf_clockconfig(void)
{
  uint32_t regval;
  uint32_t timeout;
  uint32_t xth_sf;
  bool xth_ok = false;

  /* 1. Unlock PMU and RCM register banks (kept unlocked for drivers) */

  putreg32(PMU_CPR_UNLOCK_KEY, UM324XF_PMU_CPR);
  putreg32(RCM_RCMPR_UNLOCK_KEY, UM324XF_RCM_RCMPR);

  /* 2. Configure BOR (1.85 V), PDR, and RESETN glitch filter */

  putreg32(0x0000a383ul, UM324XF_PMU_VDCR);
  putreg32(0x00000025ul, UM324XF_PMU_SASR);
  modifyreg32(UM324XF_RCM_EXRSTFER, 0, RCM_EXRSTFER_EXT_FILTER_EN);

  /* 3. Enable high-frequency core analog boost mode (336 MHz operation) */

  putreg32(0x77bbbb77ul, UM324XF_ANALOG_BASE + 0x01c0);
  putreg32(0xa5a55a5aul, UM324XF_ANALOG_BASE + 0x0000);
  regval = getreg32(UM324XF_ANALOG_BASE + 0x0038);
  putreg32((regval & ~0xful) | 0xaul, UM324XF_ANALOG_BASE + 0x0038);
  putreg32(0x00000000ul, UM324XF_ANALOG_BASE + 0x01c0);
  putreg32(0xfffffffful, UM324XF_ANALOG_BASE + 0x0000);
  __asm__ __volatile__ ("dsb\nisb" ::: "memory");

  /* 4. Raise eFlash read latency to max (6 wait states @ 336 MHz) first */

  putreg32(EFC_TIME_REGWE_KEY |
           (6ul << EFC_TIME_RWAITCYC_SHIFT) |
           (335ul << EFC_TIME_FREQ_SHIFT),
           UM324XF_EFC_TIME);

  /* 5. Ensure internal RCH (48 MHz) is running and switch SYSCLK to RCH/2 */

  modifyreg32(UM324XF_RCM_CR0, 0, RCM_CR0_RCH_EN);
  timeout = UM324XF_PLL_TIMEOUT;
  while (((getreg32(UM324XF_RCM_CR0) & RCM_CR0_RCH_STB) == 0) &&
         (--timeout > 0))
    {
    }

  modifyreg32(UM324XF_RCM_CFGR0, RCM_CFGR0_SYS_SW_MASK,
              RCM_CFGR0_SYS_SW_RCH);
  timeout = UM324XF_PLL_TIMEOUT;
  while (((getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_SYS_SWS_MASK) !=
          RCM_CFGR0_SYS_SWS_RCH) && (--timeout > 0))
    {
    }

  /* 6. Return PLLSRC mux to RCH while any previous XTH still oscillates */

  if ((getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLLSRC_XTH) != 0)
    {
      modifyreg32(UM324XF_RCM_CR0, RCM_CR0_PLL0EN | RCM_CR0_PLL1EN, 0);
      timeout = UM324XF_PLL_TIMEOUT;
      while (((getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLL0STB) != 0) &&
             (--timeout > 0))
        {
        }

      modifyreg32(UM324XF_RCM_CR0, RCM_CR0_PLLSRC_XTH, 0);
      __asm__ __volatile__ ("dsb" ::: "memory");
    }

  /* Restore clean baseline RCM dividers (RCH/2 = 24 MHz) */

  putreg32(0x00200421ul, UM324XF_RCM_CR0);
  putreg32(0x09008040ul, UM324XF_RCM_CFGR0);
  putreg32(0x00012ee0ul, UM324XF_RCM_PLLTSR);
  putreg32(0x00000000ul, UM324XF_RCM_CIER);
  putreg32(0xfffffffful, UM324XF_RCM_CIFR);

  /* 7. Enable SRAM0/1/2, GPIO ports A..E,H, and RTC backup domain clocks */

  modifyreg32(UM324XF_RCM_AHBCKENR, 0,
              RCM_AHB_SRAM0 | RCM_AHB_SRAM1 | RCM_AHB_SRAM2);
  modifyreg32(UM324XF_RCM_AHBRSTR,
              RCM_AHB_SRAM0 | RCM_AHB_SRAM1 | RCM_AHB_SRAM2, 0);

  modifyreg32(UM324XF_RCM_AHB1CKENR, 0,
              RCM_AHB1_GPIOA | RCM_AHB1_GPIOB | RCM_AHB1_GPIOC |
              RCM_AHB1_GPIOD | RCM_AHB1_GPIOE | RCM_AHB1_GPIOH);
  modifyreg32(UM324XF_RCM_AHB1RSTR,
              RCM_AHB1_GPIOA | RCM_AHB1_GPIOB | RCM_AHB1_GPIOC |
              RCM_AHB1_GPIOD | RCM_AHB1_GPIOE | RCM_AHB1_GPIOH, 0);
  (void)getreg32(UM324XF_RCM_AHB1CKENR);

  modifyreg32(UM324XF_PMU_FCCR, 0, PMU_FCCR_RTCEN);
  modifyreg32(UM324XF_PMU_FRCR, PMU_FRCR_RTCRST, 0);

  /* 8. Set PH0/PH1 to Analog (no pull) and start external XTH crystal */

  modifyreg32(UM324XF_GPIOH_BASE + UM324XF_GPIO_MODE_OFFSET, 0,
              (UM324XF_GPIO_HWMODE_ANALOG << 0) |
              (UM324XF_GPIO_HWMODE_ANALOG << 2));
  modifyreg32(UM324XF_GPIOH_BASE + UM324XF_GPIO_PULL_OFFSET,
              (3ul << 16) | 3ul, 0);

#if BOARD_XTAL_FREQUENCY <= 4000000ul
  xth_sf = RCM_CR0_XTH_SF_1M_4M;
#elif BOARD_XTAL_FREQUENCY <= 12000000ul
  xth_sf = RCM_CR0_XTH_SF_4M_12M;
#elif BOARD_XTAL_FREQUENCY <= 24000000ul
  xth_sf = RCM_CR0_XTH_SF_12M_24M;
#else
  xth_sf = RCM_CR0_XTH_SF_24M_48M;
#endif

  modifyreg32(UM324XF_RCM_CR0,
              RCM_CR0_XTH_SF_MASK | RCM_CR0_XTHSS_MASK | RCM_CR0_XTH_BYP,
              xth_sf | RCM_CR0_XTHSS_16384);
  modifyreg32(UM324XF_RCM_CR0, 0, RCM_CR0_XTH_EN);

  timeout = UM324XF_XTH_TIMEOUT;
  while (timeout-- > 0)
    {
      if ((getreg32(UM324XF_RCM_CR0) & RCM_CR0_XTH_STB) != 0)
        {
          xth_ok = true;
          break;
        }
    }

  /* 9. Configure PLL0 for 336 MHz (or fallback to RCH/2 -> 336 MHz) */

  putreg32(0x00000000ul, UM324XF_RCM_PLL0CFGR1);
  putreg32(0x08000000ul, UM324XF_RCM_PLL0CFGR2); /* Integer PLL mode */

  if (xth_ok)
    {
      modifyreg32(UM324XF_RCM_CR0, 0, RCM_CR0_PLLSRC_XTH);
      __asm__ __volatile__ ("dsb" ::: "memory");
      putreg32(((BOARD_PLL0_DM << RCM_PLL0CFGR0_DM_SHIFT) &
                RCM_PLL0CFGR0_DM_MASK) |
               ((BOARD_PLL0_DN << RCM_PLL0CFGR0_DN_SHIFT) &
                RCM_PLL0CFGR0_DN_MASK) |
               ((BOARD_PLL0_DP << RCM_PLL0CFGR0_DP_SHIFT) &
                RCM_PLL0CFGR0_DP_MASK) |
               RCM_PLL0CFGR0_CFGEN,
               UM324XF_RCM_PLL0CFGR0);
    }
  else
    {
      /* Crystal failed: disable XTH and lock PLL0 from 24 MHz RCH/2 */

      modifyreg32(UM324XF_RCM_CR0, RCM_CR0_XTH_EN | RCM_CR0_PLLSRC_XTH, 0);
      __asm__ __volatile__ ("dsb" ::: "memory");
      putreg32(((FALLBACK_PLL0_DM << RCM_PLL0CFGR0_DM_SHIFT) &
                RCM_PLL0CFGR0_DM_MASK) |
               ((FALLBACK_PLL0_DN << RCM_PLL0CFGR0_DN_SHIFT) &
                RCM_PLL0CFGR0_DN_MASK) |
               ((FALLBACK_PLL0_DP << RCM_PLL0CFGR0_DP_SHIFT) &
                RCM_PLL0CFGR0_DP_MASK) |
               RCM_PLL0CFGR0_CFGEN,
               UM324XF_RCM_PLL0CFGR0);
    }

  /* 10. Set bus dividers:
   *     AHB  = /1 (336 MHz)
   *     APB0 = /2 (168 MHz)
   *     APB1 = /1 (336 MHz)
   *     APB2 = /1 (336 MHz)
   *     APB3 = /4 ( 84 MHz)
   *     USB/SDIO = PLL0 / 7 = 48.000 MHz
   */

  regval = getreg32(UM324XF_RCM_CFGR0);
  regval &= ~(RCM_CFGR0_AHB_DIV_MASK | RCM_CFGR0_APB0_DIV_MASK |
              RCM_CFGR0_APB1_DIV_MASK | RCM_CFGR0_APB2_DIV_MASK |
              RCM_CFGR0_APB3_DIV_MASK);
  regval |= (RCM_BUS_DIV1 << RCM_CFGR0_AHB_DIV_SHIFT) |
            (RCM_BUS_DIV2 << RCM_CFGR0_APB0_DIV_SHIFT) |
            (RCM_BUS_DIV1 << RCM_CFGR0_APB1_DIV_SHIFT) |
            (RCM_BUS_DIV1 << RCM_CFGR0_APB2_DIV_SHIFT) |
            (RCM_BUS_DIV4 << RCM_CFGR0_APB3_DIV_SHIFT);
  putreg32(regval, UM324XF_RCM_CFGR0);

  modifyreg32(UM324XF_RCM_CFGR1, RCM_CFGR1_USB_SDIO_DIV_MASK,
              RCM_CFGR1_USB_SDIO_DIV7);

  /* 11. Enable PLL0, wait for lock, and switch SYSCLK to PLL0 */

  modifyreg32(UM324XF_RCM_CR0, 0, RCM_CR0_PLL0EN);
  timeout = UM324XF_PLL_TIMEOUT;
  while (((getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLL0STB) == 0) &&
         (--timeout > 0))
    {
    }

  if ((getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLL0STB) != 0)
    {
      modifyreg32(UM324XF_RCM_CFGR0, RCM_CFGR0_SYS_SW_MASK,
                  RCM_CFGR0_SYS_SW_PLL0);
      timeout = UM324XF_PLL_TIMEOUT;
      while (((getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_SYS_SWS_MASK) !=
              RCM_CFGR0_SYS_SWS_PLL0) && (--timeout > 0))
        {
        }
    }

  /* 12. Enable 4 KB ICACHE (with prefetch) and 512 B DCACHE for eFlash */

  um324xf_icache_restart();
  um324xf_dcache_restart();
}

bool um324xf_using_xth(void)
{
  return (getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLLSRC_XTH) != 0;
}

uint32_t um324xf_get_sysclk(void)
{
  uint32_t cfgr0 = getreg32(UM324XF_RCM_CFGR0);
  uint32_t rchdiv = ((cfgr0 & RCM_CFGR0_RCH_DIV_MASK) >>
                     RCM_CFGR0_RCH_DIV_SHIFT) + 1ul;
  uint32_t sws = cfgr0 & RCM_CFGR0_SYS_SWS_MASK;

  if (sws == RCM_CFGR0_SYS_SWS_RCH)
    {
      return UM324XF_RCH_FREQ / rchdiv;
    }
  else if (sws == RCM_CFGR0_SYS_SWS_XTH)
    {
      return BOARD_XTAL_FREQUENCY;
    }
  else if (sws == RCM_CFGR0_SYS_SWS_PLL0)
    {
      uint32_t pll0 = getreg32(UM324XF_RCM_PLL0CFGR0);
      uint32_t dm = (pll0 & RCM_PLL0CFGR0_DM_MASK) >> RCM_PLL0CFGR0_DM_SHIFT;
      uint32_t dn = (pll0 & RCM_PLL0CFGR0_DN_MASK) >> RCM_PLL0CFGR0_DN_SHIFT;
      uint32_t dp = (pll0 & RCM_PLL0CFGR0_DP_MASK) >> RCM_PLL0CFGR0_DP_SHIFT;
      uint32_t fref_khz;

      if (dm == 0 || dp == 0)
        {
          return 0;
        }

      if ((getreg32(UM324XF_RCM_CR0) & RCM_CR0_PLLSRC_XTH) != 0)
        {
          fref_khz = BOARD_XTAL_FREQUENCY / 1000ul;
        }
      else
        {
          fref_khz = (UM324XF_RCH_FREQ / rchdiv) / 1000ul;
        }

      return (((fref_khz * dn) / dm) / dp) * 1000ul;
    }

  return ((getreg32(UM324XF_PMU_XTLCR) & PMU_XTLCR_LSCLK_SEL) != 0) ?
         UM324XF_XTL_FREQ : UM324XF_RCL_FREQ;
}

uint32_t um324xf_get_hclk(void)
{
  uint32_t div = (getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_AHB_DIV_MASK) >>
                 RCM_CFGR0_AHB_DIV_SHIFT;

  return um324xf_get_sysclk() >> g_bus_presc_shift[div];
}

uint32_t um324xf_get_pclk0(void)
{
  uint32_t div = (getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_APB0_DIV_MASK) >>
                 RCM_CFGR0_APB0_DIV_SHIFT;

  return um324xf_get_hclk() >> g_bus_presc_shift[div];
}

uint32_t um324xf_get_pclk1(void)
{
  uint32_t div = (getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_APB1_DIV_MASK) >>
                 RCM_CFGR0_APB1_DIV_SHIFT;

  return um324xf_get_hclk() >> g_bus_presc_shift[div];
}

uint32_t um324xf_get_pclk2(void)
{
  uint32_t div = (getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_APB2_DIV_MASK) >>
                 RCM_CFGR0_APB2_DIV_SHIFT;

  return um324xf_get_hclk() >> g_bus_presc_shift[div];
}

uint32_t um324xf_get_pclk3(void)
{
  uint32_t div = (getreg32(UM324XF_RCM_CFGR0) & RCM_CFGR0_APB3_DIV_MASK) >>
                 RCM_CFGR0_APB3_DIV_SHIFT;

  return um324xf_get_hclk() >> g_bus_presc_shift[div];
}
