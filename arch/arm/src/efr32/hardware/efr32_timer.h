/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_timer.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_TIMER_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_TIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Number of compare/capture channels of each TIMER */

#define EFR32_TIMER_NCC                 3

/* Register offsets *********************************************************/

#define EFR32_TIMER_CFG_OFFSET          0x0004  /* Configuration */
#define EFR32_TIMER_CTRL_OFFSET         0x0008  /* Control */
#define EFR32_TIMER_CMD_OFFSET          0x000c  /* Command */
#define EFR32_TIMER_STATUS_OFFSET       0x0010  /* Status */
#define EFR32_TIMER_IF_OFFSET           0x0014  /* Interrupt flags */
#define EFR32_TIMER_IEN_OFFSET          0x0018  /* Interrupt enables */
#define EFR32_TIMER_TOP_OFFSET          0x001c  /* Counter top value */
#define EFR32_TIMER_TOPB_OFFSET         0x0020  /* Counter top buffer */
#define EFR32_TIMER_CNT_OFFSET          0x0024  /* Counter value */
#define EFR32_TIMER_LOCK_OFFSET         0x002c  /* Configuration lock */
#define EFR32_TIMER_EN_OFFSET           0x0030  /* Module enable */

/* Compare/capture channel n (0-2) registers */

#define EFR32_TIMER_CC_OFFSET(n)        (0x0060 + 0x0020 * (n))

#define EFR32_TIMER_CC_CFG_OFFSET(n)    (EFR32_TIMER_CC_OFFSET(n) + 0x0000)
#define EFR32_TIMER_CC_CTRL_OFFSET(n)   (EFR32_TIMER_CC_OFFSET(n) + 0x0004)
#define EFR32_TIMER_CC_OC_OFFSET(n)     (EFR32_TIMER_CC_OFFSET(n) + 0x0008)
#define EFR32_TIMER_CC_OCB_OFFSET(n)    (EFR32_TIMER_CC_OFFSET(n) + 0x0010)

/* Register bit definitions *************************************************/

/* Configuration (write only while TIMER_EN_EN is clear) */

#define TIMER_CFG_MODE_SHIFT            (0)       /* Counter mode */
#define TIMER_CFG_MODE_MASK             (0x3 << TIMER_CFG_MODE_SHIFT)
#  define TIMER_CFG_MODE_UP             (0x0 << TIMER_CFG_MODE_SHIFT)
#  define TIMER_CFG_MODE_DOWN           (0x1 << TIMER_CFG_MODE_SHIFT)
#  define TIMER_CFG_MODE_UPDOWN         (0x2 << TIMER_CFG_MODE_SHIFT)
#  define TIMER_CFG_MODE_QDEC           (0x3 << TIMER_CFG_MODE_SHIFT)
#define TIMER_CFG_SYNC                  (1 << 3)  /* Start/stop with others */
#define TIMER_CFG_OSMEN                 (1 << 4)  /* One-shot mode */
#define TIMER_CFG_QDM                   (1 << 5)  /* Quadrature X4 mode */
#define TIMER_CFG_DEBUGRUN              (1 << 6)  /* Keep running when halted */
#define TIMER_CFG_DMACLRACT             (1 << 7)
#define TIMER_CFG_CLKSEL_SHIFT          (8)       /* Clock source */
#define TIMER_CFG_CLKSEL_MASK           (0x3 << TIMER_CFG_CLKSEL_SHIFT)
#  define TIMER_CFG_CLKSEL_PRESC        (0x0 << TIMER_CFG_CLKSEL_SHIFT)
#  define TIMER_CFG_CLKSEL_CC1          (0x1 << TIMER_CFG_CLKSEL_SHIFT)
#  define TIMER_CFG_CLKSEL_TIMEROUF     (0x2 << TIMER_CFG_CLKSEL_SHIFT)
#define TIMER_CFG_RETIMEEN              (1 << 10)
#define TIMER_CFG_DISSYNCOUT            (1 << 11)
#define TIMER_CFG_RETIMESEL             (1 << 12)
#define TIMER_CFG_ATI                   (1 << 16)
#define TIMER_CFG_RSSCOIST              (1 << 17)
#define TIMER_CFG_PRESC_SHIFT           (18)      /* Clock divided by PRESC+1 */
#define TIMER_CFG_PRESC_MASK            (0x3ff << TIMER_CFG_PRESC_SHIFT)
#  define TIMER_CFG_PRESC(n)            ((uint32_t)(n) << TIMER_CFG_PRESC_SHIFT)
#define TIMER_CFG_PRESC_MAX             1023

/* Command */

#define TIMER_CMD_START                 (1 << 0)
#define TIMER_CMD_STOP                  (1 << 1)

/* Status */

#define TIMER_STATUS_RUNNING            (1 << 0)
#define TIMER_STATUS_DIR                (1 << 1)  /* Counting down */
#define TIMER_STATUS_TOPBV              (1 << 2)  /* TOPB not yet in TOP */
#define TIMER_STATUS_TIMERLOCKSTATUS    (1 << 4)
#define TIMER_STATUS_SYNCBUSY           (1 << 6)
#define TIMER_STATUS_OCBV(n)            (1 << (8 + (n)))

/* Interrupt flags and enables */

#define TIMER_INT_OF                    (1 << 0)  /* Overflow */
#define TIMER_INT_UF                    (1 << 1)  /* Underflow */
#define TIMER_INT_DIRCHG                (1 << 2)  /* Direction change */
#define TIMER_INT_CC(n)                 (1 << (4 + (n)))

/* Configuration lock */

#define TIMER_LOCK_LOCKKEY_UNLOCK       0xce80

/* Module enable */

#define TIMER_EN_EN                     (1 << 0)
#define TIMER_EN_DISABLING              (1 << 1)  /* Disable in progress */

/* CC channel configuration (write only while TIMER_EN_EN is clear) */

#define TIMER_CC_CFG_MODE_SHIFT         (0)
#define TIMER_CC_CFG_MODE_MASK          (0x3 << TIMER_CC_CFG_MODE_SHIFT)
#  define TIMER_CC_CFG_MODE_OFF         (0x0 << TIMER_CC_CFG_MODE_SHIFT)
#  define TIMER_CC_CFG_MODE_INPUTCAPTURE (0x1 << TIMER_CC_CFG_MODE_SHIFT)
#  define TIMER_CC_CFG_MODE_OUTPUTCOMPARE (0x2 << TIMER_CC_CFG_MODE_SHIFT)
#  define TIMER_CC_CFG_MODE_PWM         (0x3 << TIMER_CC_CFG_MODE_SHIFT)
#define TIMER_CC_CFG_COIST              (1 << 4)  /* Initial output state */

/* CC channel control */

#define TIMER_CC_CTRL_OUTINV            (1 << 2)  /* Invert the output */

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_TIMER_H */
