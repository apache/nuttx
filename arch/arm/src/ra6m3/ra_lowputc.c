/****************************************************************************
 * arch/arm/src/ra6m3/ra_lowputc.c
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

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/spinlock.h>

#include "arm_internal.h"
#include "ra_lowputc.h"
#include "ra_gpio.h"
#include "hardware/ra_sci.h"
#include "hardware/ra_system.h"
#include "hardware/ra6m3_mstp.h"

/* The board.h file may redefine pin configurations defined in ra_pinmap.h */

#include <arch/board/board.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Is there a serial console? */

#if defined(CONFIG_SCI9_SERIAL_CONSOLE) && defined(CONFIG_RA_SCI9_UART)
#define HAVE_CONSOLE    1
#else
#ifndef CONFIG_NO_SERIAL_CONSOLE
#warning "No valid CONFIG_SCI9_SERIAL_CONSOLE Setting"
#endif

#undef CONFIG_SCI9_SERIAL_CONSOLE
#undef HAVE_CONSOLE
#endif

#if defined(HAVE_CONSOLE)

/* Select SCI parameters for the selected console */

#  define RA_CONSOLE_BASE     R_SCI9_BASE
#  define RA_CONSOLE_MSTP     R_MSTP_MSTPCRB_SCI9
#  define RA_CONSOLE_BAUD     CONFIG_SCI9_BAUD

/* The SCI baud clock is PCLKA (the common ra_sci_serial.c baud clock).
 * With SMR left at its reset value and SEMR.BGDM|ABCS set, the divider
 * coefficient is 8:
 *   BRR = (RA_PCKA_FREQUENCY / (8 * baud)) - 1
 */

#  define RA_CONSOLE_BRR (((RA_PCKA_FREQUENCY) + (8 * (RA_CONSOLE_BAUD) / 2)) / \
                         (8 * (RA_CONSOLE_BAUD)) - 1)

#endif

/* Configuration ************************************************************/

/****************************************************************************
 * Private Types
 ****************************************************************************/

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/
#ifdef HAVE_CONSOLE
static spinlock_t g_ra_lowputc_lock = SP_UNLOCKED;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_lowputc
 *
 * Description:
 *   Output one byte on the serial console
 *
 ****************************************************************************/

void arm_lowputc(char ch)
{
#ifdef HAVE_CONSOLE
  irqstate_t flags;

  for (; ; )
    {
      while ((getreg8(RA_CONSOLE_BASE + R_SCI_SSR_OFFSET)
        & R_SCI_SSR_TEND) == 0)
        {
        }

      /* Disable interrupts so that the test and the transmission are
       * atomic.
       */

      flags = spin_lock_irqsave(&g_ra_lowputc_lock);
      if ((getreg8(RA_CONSOLE_BASE + R_SCI_SSR_OFFSET)
        & R_SCI_SSR_TEND)  == R_SCI_SSR_TEND)
        {
          /* Send the character */

          putreg8(ch, RA_CONSOLE_BASE + R_SCI_TDR_OFFSET);

          spin_unlock_irqrestore(&g_ra_lowputc_lock, flags);
          return;
        }

      spin_unlock_irqrestore(&g_ra_lowputc_lock, flags);
    }
#endif
}

/****************************************************************************
 * Name: up_putc
 *
 * Description:
 *   Provide priority, low-level access to support OS debug writes
 *
 ****************************************************************************/

void up_putc(int ch)
{
#ifdef HAVE_CONSOLE
  arm_lowputc(ch);
#endif
}

/****************************************************************************
 * Name: ra_lowsetup
 *
 * Description:
 *   This performs basic initialization of the SCI used for the serial
 *   console.  Its purpose is to get the console output available as soon
 *   as possible.
 *
 ****************************************************************************/

void ra_lowsetup(void)
{
#ifdef HAVE_CONSOLE
  uint32_t regval;

  /* Configure only the console's own pins.  This must key off which
   * channel is the console (CONFIG_SCI9_SERIAL_CONSOLE), not off which
   * SCI drivers are built in (CONFIG_RA_SCI9_UART): several channels
   * may be enabled at once, but ra_lowsetup only ever brings up the one
   * that is the console.
   */

  ra_configgpio(GPIO_SCI9_RX);
  ra_configgpio(GPIO_SCI9_TX);

  putreg16(((R_SYSTEM_PRCR_PRKEY_VALUE << R_SYSTEM_PRCR_PRKEY_SHIFT) |
            R_SYSTEM_PRCR_PRC1), R_SYSTEM_PRCR);
  modifyreg32(R_MSTP_MSTPCRB, RA_CONSOLE_MSTP, 0);
  putreg16((R_SYSTEM_PRCR_PRKEY_VALUE << R_SYSTEM_PRCR_PRKEY_SHIFT),
           R_SYSTEM_PRCR);

  regval = 0;
  putreg8(regval, RA_CONSOLE_BASE + R_SCI_SCR_OFFSET);

  putreg8((R_SCI_SEMR_BGDM | R_SCI_SEMR_ABCS),
          RA_CONSOLE_BASE + R_SCI_SEMR_OFFSET);

  regval = RA_CONSOLE_BRR;
  putreg8(regval, RA_CONSOLE_BASE + R_SCI_BRR_OFFSET);

  regval = (R_SCI_SCR_TE | R_SCI_SCR_RE);
  putreg8(regval, RA_CONSOLE_BASE + R_SCI_SCR_OFFSET);
#endif /* HAVE_CONSOLE */
}
