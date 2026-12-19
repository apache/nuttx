/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_usbhs.c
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
#include <errno.h>
#include <nuttx/debug.h>

#include <arch/board/board.h>

#include "chip.h"
#include "arm_internal.h"
#include "gd32h7_usbhs.h"
#include "hardware/gd32h7_pmu.h"
#include "hardware/gd32h7_rcu.h"
#include "hardware/gd32h7_usbhs.h"

#ifdef CONFIG_GD32H7_USBHS

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_GD32H7_USBHS0

/* PLLUSBHS0 factors, from board.h.  The PLL output must be 480 MHz: the
 * 60 MHz clock of the high-speed PHY is that output divided by 8.  Divided
 * by BOARD_USBHS0_DV it must give the 48 MHz clock.
 */

#if !defined(BOARD_PLLUSBHS0_PREDV) || !defined(BOARD_PLLUSBHS0_MF) || \
    !defined(BOARD_USBHS0_DV)
#  error "board.h must define BOARD_PLLUSBHS0_PREDV/MF and BOARD_USBHS0_DV"
#endif

#if BOARD_PLLUSBHS0_PREDV < 1 || BOARD_PLLUSBHS0_PREDV > 15
#  error "BOARD_PLLUSBHS0_PREDV out of range (1-15)"
#endif

#if BOARD_PLLUSBHS0_MF < 16 || BOARD_PLLUSBHS0_MF > 127
#  error "BOARD_PLLUSBHS0_MF out of range (16-127)"
#endif

#if BOARD_USBHS0_DV < 2 || BOARD_USBHS0_DV > 16 || (BOARD_USBHS0_DV & 1) != 0
#  error "BOARD_USBHS0_DV must be an even divisor from 2 to 16"
#endif

#define GD32_PLLUSBHS0_FREQUENCY \
  (BOARD_HXTAL_FREQUENCY / BOARD_PLLUSBHS0_PREDV * BOARD_PLLUSBHS0_MF)

#if GD32_PLLUSBHS0_FREQUENCY != 480000000
#  error "PLLUSBHS0 must run at 480 MHz"
#endif

#if GD32_PLLUSBHS0_FREQUENCY / BOARD_USBHS0_DV != 48000000
#  error "PLLUSBHS0 / BOARD_USBHS0_DV must be 48 MHz"
#endif

#define GD32_USBHS0DV_CODE         ((BOARD_USBHS0_DV / 2) - 1)

/* USBHS0 registers used here: hardware/gd32h7_usbhs.h names the registers of
 * the one controller that a driver owns.
 */

#define GD32_USBHS0_GUSBCFG        (GD32H7_USBHS0_BASE + \
                                    GD32_USBHS_GUSBCFG_OFFSET)
#define GD32_USBHS0_GCCFG          (GD32H7_USBHS0_BASE + \
                                    GD32_USBHS_GCCFG_OFFSET)

/* PLLUSBHS0 lock timeout, in loop counts */

#define GD32_PLLUSB_TIMEOUT        0x100000

#endif /* CONFIG_GD32H7_USBHS0 */

#ifdef CONFIG_GD32H7_USBHS1

/* The USBHS1 of the GD32H77x/78x has no PLL of its own: its 48 MHz clock is
 * PLL1Q / BOARD_USBHS1_PSC.  gd32h7_clockconfig.c starts PLL1.
 */

#if !defined(BOARD_PLL1_PSC) || !defined(BOARD_USBHS1_PSC)
#  error "board.h must define BOARD_PLL1_PSC/N/P/Q/R and BOARD_USBHS1_PSC"
#endif

#if BOARD_USBHS1_PSC < 1 || BOARD_USBHS1_PSC > 8
#  error "BOARD_USBHS1_PSC out of range (1-8)"
#endif

#if BOARD_HXTAL_FREQUENCY / BOARD_PLL1_PSC * BOARD_PLL1_N != \
    48000000 * BOARD_PLL1_Q * BOARD_USBHS1_PSC
#  error "PLL1Q / BOARD_USBHS1_PSC must be 48 MHz"
#endif

#define GD32_USB48MSEL_PLL1Q       2

#endif /* CONFIG_GD32H7_USBHS1 */

/* USB 3.3 V regulator controls: PMU_CTL2 on the GD32H73x/75x, PMU_CTL3
 * (same bits, same offset 0x10) on the GD32H77x/78x.
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32_PMU_USBREG          GD32H7_PMU_CTL3
#  define GD32_PMU_USBSEN          PMU_CTL3_USBSEN
#  define GD32_PMU_VUSB33DEN       PMU_CTL3_VUSB33DEN
#  define GD32_PMU_USB33RF         PMU_CTL3_USB33RF
#else
#  define GD32_PMU_USBREG          GD32H7_PMU_CTL2
#  define GD32_PMU_USBSEN          PMU_CTL2_USBSEN
#  define GD32_PMU_VUSB33DEN       PMU_CTL2_VUSB33DEN
#  define GD32_PMU_USB33RF         PMU_CTL2_USB33RF
#endif

/* USB 3.3 V regulator ready timeout, in loop counts */

#define GD32_USB33_TIMEOUT         0x100000

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbhs0_clock
 *
 * Description:
 *   Clock the USBHS0 and its embedded high-speed PHY, as the GigaDevice
 *   USBHS library does:
 *
 *   1. Enable the USBHS0 AHB clock.  The ULPI clock stays off.
 *   2. Program PLLUSBHS0 from HXTAL to 480 MHz.  Its output divided by
 *      USBHS0DV is the 48 MHz clock that the PHY uses at full and low
 *      speed; the 60 MHz high-speed clock is its output divided by 8.
 *   3. Select PLLUSBHS0/USBHS0DV as the USBHS0 48 MHz clock and 60 MHz as
 *      the USBHS0 clock.  USBHS0SWEN is left at zero, so the USBHS0 block
 *      switches between the two by itself.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_USBHS0
static int gd32_usbhs0_clock(void)
{
  uint32_t timeout;

  /* USBHS0 AHB clock and embedded high-speed PHY.  PLLUSBHS0 does not lock
   * (RCU_ADDCTL1.PLLUSBHS0STB stays clear) until the embedded HS PHY is
   * selected in GUSBCFG and powered in GCCFG; the GigaDevice examples also
   * start the PLL after the core setup.
   */

  modifyreg32(GD32H7_RCU_AHB1EN, 0, RCU_AHB1EN_USBHS0EN);
  modifyreg32(GD32_USBHS0_GUSBCFG, OTG_GUSBCFG_EMBPHYFS,
              OTG_GUSBCFG_EMBPHYHS);
  modifyreg32(GD32_USBHS0_GCCFG, 0, OTG_GCCFG_PWRON);

  /* PLLUSBHS0: disable it, select HXTAL and program the factors */

  modifyreg32(GD32H7_RCU_ADDCTL1, RCU_ADDCTL1_PLLUSBHS0EN, 0);
  modifyreg32(GD32H7_RCU_USBCLKCTL, RCU_USBCLKCTL_PLLUSBHS0PRESEL, 0);

  modifyreg32(GD32H7_RCU_PLLUSBCFG,
              RCU_PLLUSBCFG_PLLUSBHS0PREDV_MASK |
              RCU_PLLUSBCFG_USBHS0DV_MASK |
              RCU_PLLUSBCFG_PLLUSBHS0MF_MASK,
              (BOARD_PLLUSBHS0_PREDV <<
               RCU_PLLUSBCFG_PLLUSBHS0PREDV_SHIFT) |
              (GD32_USBHS0DV_CODE << RCU_PLLUSBCFG_USBHS0DV_SHIFT) |
              (BOARD_PLLUSBHS0_MF << RCU_PLLUSBCFG_PLLUSBHS0MF_SHIFT));

  modifyreg32(GD32H7_RCU_ADDCTL1, 0, RCU_ADDCTL1_PLLUSBHS0EN);
  for (timeout = 0; timeout < GD32_PLLUSB_TIMEOUT; timeout++)
    {
      if ((getreg32(GD32H7_RCU_ADDCTL1) & RCU_ADDCTL1_PLLUSBHS0STB) != 0)
        {
          break;
        }
    }

  if (timeout >= GD32_PLLUSB_TIMEOUT)
    {
      uerr("ERROR: PLLUSBHS0 did not lock\n");
      return -ETIMEDOUT;
    }

  /* USBHS0 48 MHz clock = PLLUSBHS0 / USBHS0DV, USBHS0 clock = 60 MHz */

  modifyreg32(GD32H7_RCU_USBCLKCTL,
              RCU_USBCLKCTL_USBHS048MSEL_MASK | RCU_USBCLKCTL_USBHS0SWEN,
              (1 << RCU_USBCLKCTL_USBHS048MSEL_SHIFT) |
              RCU_USBCLKCTL_USBHS0SEL);

  return OK;
}
#endif

/****************************************************************************
 * Name: gd32_usbhs1_clock
 *
 * Description:
 *   Clock the USBHS1 of the GD32H77x/78x and its embedded full-speed PHY:
 *   select PLL1Q / BOARD_USBHS1_PSC as the 48 MHz clock and enable the AHB
 *   clock.  The ULPI clock stays off.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_USBHS1
static int gd32_usbhs1_clock(void)
{
  modifyreg32(GD32H7_RCU_USBCLKCTL,
              RCU_USBCLKCTL_USBHS148MSEL_MASK | RCU_USBCLKCTL_USBHS1PSC_MASK,
              (GD32_USB48MSEL_PLL1Q << RCU_USBCLKCTL_USBHS148MSEL_SHIFT) |
              ((BOARD_USBHS1_PSC - 1) << RCU_USBCLKCTL_USBHS1PSC_SHIFT));

  modifyreg32(GD32H7_RCU_AHB1EN, 0, RCU_AHB1EN_USBHS1EN);
  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_usbhs_clockconfig
 *
 * Description:
 *   Power the USB PHYs and clock one of the USBHS controllers.  Called by
 *   the USB device and the USB host drivers.
 *
 * Input Parameters:
 *   port - 0: USBHS0; 1: USBHS1
 *
 * Returned Value:
 *   Zero on success; -ETIMEDOUT if the regulator or the PLL does not get
 *   ready; -ENODEV if the controller is not enabled.
 *
 ****************************************************************************/

int gd32_usbhs_clockconfig(int port)
{
  uint32_t timeout;

  /* USB 3.3 V regulator and its level detector, common to both PHYs */

  modifyreg32(GD32_PMU_USBREG, 0, GD32_PMU_USBSEN | GD32_PMU_VUSB33DEN);
  for (timeout = 0; timeout < GD32_USB33_TIMEOUT; timeout++)
    {
      if ((getreg32(GD32_PMU_USBREG) & GD32_PMU_USB33RF) != 0)
        {
          break;
        }
    }

  if (timeout >= GD32_USB33_TIMEOUT)
    {
      uerr("ERROR: USB 3.3 V regulator not ready\n");
      return -ETIMEDOUT;
    }

  switch (port)
    {
#ifdef CONFIG_GD32H7_USBHS0
      case 0:
        return gd32_usbhs0_clock();
#endif

#ifdef CONFIG_GD32H7_USBHS1
      case 1:
        return gd32_usbhs1_clock();
#endif

      default:
        return -ENODEV;
    }
}

#endif /* CONFIG_GD32H7_USBHS */
