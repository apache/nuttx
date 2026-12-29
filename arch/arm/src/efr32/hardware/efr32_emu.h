/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_emu.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EMU_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EMU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define EFR32_EMU_IF_OFFSET       0x0064  /* Interrupt flags */
#define EFR32_EMU_IEN_OFFSET      0x0068  /* Interrupt enables */
#define EFR32_EMU_CMD_OFFSET      0x0070  /* Command */
#define EFR32_EMU_TEMP_OFFSET     0x0088  /* Temperature */

/* Register addresses *******************************************************/

#define EFR32_EMU_IF              (EFR32_EMU_BASE + EFR32_EMU_IF_OFFSET)
#define EFR32_EMU_IEN             (EFR32_EMU_BASE + EFR32_EMU_IEN_OFFSET)
#define EFR32_EMU_CMD             (EFR32_EMU_BASE + EFR32_EMU_CMD_OFFSET)
#define EFR32_EMU_TEMP            (EFR32_EMU_BASE + EFR32_EMU_TEMP_OFFSET)

#define EFR32_EMU_IF_CLR          (EFR32_EMU_IF + EFR32_CLR_OFFSET)
#define EFR32_EMU_IEN_SET         (EFR32_EMU_IEN + EFR32_SET_OFFSET)
#define EFR32_EMU_IEN_CLR         (EFR32_EMU_IEN + EFR32_CLR_OFFSET)

/* Register bit definitions *************************************************/

/* Interrupt flags and enables */

#define EMU_INT_AVDDBOD           (1 << 16) /* AVDD brown-out */
#define EMU_INT_IOVDD0BOD         (1 << 17) /* IOVDD0 brown-out */
#define EMU_INT_EM23WAKEUP        (1 << 24) /* Wake up from EM2 or EM3 */
#define EMU_INT_VSCALEDONE        (1 << 25) /* Voltage scaling done */
#define EMU_INT_TEMPAVG           (1 << 27) /* Averaged temperature updated */
#define EMU_INT_TEMP              (1 << 29) /* Temperature updated */
#define EMU_INT_TEMPLOW           (1 << 30) /* At or below the low limit */
#define EMU_INT_TEMPHIGH          (1 << 31) /* At or above the high limit */

/* Command */

#define EMU_CMD_EM4UNLATCH        (1 << 1)  /* Release the pins after EM4 */
#define EMU_CMD_TEMPAVGREQ        (1 << 4)  /* Start an averaged measurement */
#define EMU_CMD_EM01VSCALE1       (1 << 10) /* Scale to 1.0 V */
#define EMU_CMD_EM01VSCALE2       (1 << 11) /* Scale to 1.1 V */
#define EMU_CMD_RSTCAUSECLR       (1 << 17) /* Clear the reset cause */
#define EMU_CMD_TAMPERRCCLR       (1 << 18) /* Clear the tamper reset cause */

/* Temperature, in units of 0.25 K */

#define EMU_TEMP_TEMP_SHIFT       (0)       /* Last periodic measurement */
#define EMU_TEMP_TEMP_MASK        (0x7ff << EMU_TEMP_TEMP_SHIFT)
#define EMU_TEMP_TEMPAVG_SHIFT    (16)      /* Last averaged measurement */
#define EMU_TEMP_TEMPAVG_MASK     (0x7ff << EMU_TEMP_TEMPAVG_SHIFT)

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_EMU_H */
