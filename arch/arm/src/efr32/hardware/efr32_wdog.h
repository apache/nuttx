/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_wdog.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_WDOG_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_WDOG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define EFR32_WDOG_EN_OFFSET        0x0004  /* Enable */
#define EFR32_WDOG_CFG_OFFSET       0x0008  /* Configuration */
#define EFR32_WDOG_CMD_OFFSET       0x000c  /* Command */
#define EFR32_WDOG_STATUS_OFFSET    0x0014  /* Status */
#define EFR32_WDOG_IF_OFFSET        0x0018  /* Interrupt flags */
#define EFR32_WDOG_IEN_OFFSET       0x001c  /* Interrupt enables */
#define EFR32_WDOG_LOCK_OFFSET      0x0020  /* Lock */
#define EFR32_WDOG_SYNCBUSY_OFFSET  0x0024  /* Synchronization busy */

/* Register bit definitions *************************************************/

/* Enable */

#define WDOG_EN_EN                  (1 << 0)
#define WDOG_EN_DISABLING           (1 << 1)  /* Disable in progress */

/* Configuration (write only while WDOG_EN_EN is clear) */

#define WDOG_CFG_CLRSRC             (1 << 0)  /* Clear from PRS, not CMD */
#define WDOG_CFG_EM1RUN             (1 << 1)  /* Keep running in EM1 */
#define WDOG_CFG_EM2RUN             (1 << 2)  /* Keep running in EM2 */
#define WDOG_CFG_EM3RUN             (1 << 3)  /* Keep running in EM3 */
#define WDOG_CFG_EM4BLOCK           (1 << 4)  /* Block entry to EM4 */
#define WDOG_CFG_DEBUGRUN           (1 << 5)  /* Keep running when halted */
#define WDOG_CFG_WDOGRSTDIS         (1 << 8)  /* Timeout does not reset */
#define WDOG_CFG_PRS0MISSRSTEN      (1 << 9)
#define WDOG_CFG_PRS1MISSRSTEN      (1 << 10)
#define WDOG_CFG_PERSEL_SHIFT       (16)      /* Timeout 2^(PERSEL+3)+1 clocks */
#define WDOG_CFG_PERSEL_MASK        (0xf << WDOG_CFG_PERSEL_SHIFT)
#  define WDOG_CFG_PERSEL(n)        ((uint32_t)(n) << WDOG_CFG_PERSEL_SHIFT)
#define WDOG_CFG_WARNSEL_SHIFT      (24)
#define WDOG_CFG_WARNSEL_MASK       (0x3 << WDOG_CFG_WARNSEL_SHIFT)
#define WDOG_CFG_WINSEL_SHIFT       (28)
#define WDOG_CFG_WINSEL_MASK        (0x7 << WDOG_CFG_WINSEL_SHIFT)

/* Command */

#define WDOG_CMD_CLEAR              (1 << 0)  /* Clear the counter */

/* Status */

#define WDOG_STATUS_LOCK            (1 << 31) /* Configuration locked */

/* Interrupt flags and enables */

#define WDOG_INT_TOUT               (1 << 0)  /* Timeout */
#define WDOG_INT_WARN               (1 << 1)  /* Warning */
#define WDOG_INT_WIN                (1 << 2)  /* Window */
#define WDOG_INT_PEM0               (1 << 3)  /* PRS channel 0 edge missing */
#define WDOG_INT_PEM1               (1 << 4)  /* PRS channel 1 edge missing */

/* Lock */

#define WDOG_LOCK_LOCKKEY_UNLOCK    0xabe8

/* Synchronization busy */

#define WDOG_SYNCBUSY_CMD           (1 << 0)  /* CMD write pending */

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_WDOG_H */
