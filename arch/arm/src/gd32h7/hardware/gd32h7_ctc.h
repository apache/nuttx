/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_ctc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CTC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CTC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_CTC_CTL0_OFFSET    0x0000  /* Control register 0 */
#define GD32H7_CTC_CTL1_OFFSET    0x0004  /* Control register 1 */
#define GD32H7_CTC_STAT_OFFSET    0x0008  /* Status register */
#define GD32H7_CTC_INTC_OFFSET    0x000c  /* Interrupt clear register */

/* Register addresses *******************************************************/

#define GD32H7_CTC_CTL0           (GD32H7_CTC_BASE + GD32H7_CTC_CTL0_OFFSET)
#define GD32H7_CTC_CTL1           (GD32H7_CTC_BASE + GD32H7_CTC_CTL1_OFFSET)
#define GD32H7_CTC_STAT           (GD32H7_CTC_BASE + GD32H7_CTC_STAT_OFFSET)
#define GD32H7_CTC_INTC           (GD32H7_CTC_BASE + GD32H7_CTC_INTC_OFFSET)

/* Register bit definitions *************************************************/

/* Control register 0 */

#define CTC_CTL0_CKOKIE           (1 << 0)  /* Clock trim OK interrupt */
#define CTC_CTL0_CKWARNIE         (1 << 1)  /* Clock trim warning interrupt */
#define CTC_CTL0_ERRIE            (1 << 2)  /* Error interrupt */
#define CTC_CTL0_EREFIE           (1 << 3)  /* Expect reference interrupt */
#define CTC_CTL0_INTMASK          (0xf)
#define CTC_CTL0_CNTEN            (1 << 5)  /* Counter enable */
#define CTC_CTL0_AUTOTRIM         (1 << 6)  /* Hardware automatic trim */
#define CTC_CTL0_SWREFPUL         (1 << 7)  /* Software reference pulse */
#define CTC_CTL0_TRIMVALUE_SHIFT  (8)       /* Bits 8-13: IRC48M trim */
#define CTC_CTL0_TRIMVALUE_MASK   (0x3f << CTC_CTL0_TRIMVALUE_SHIFT)

/* Control register 1 */

#define CTC_CTL1_RLVALUE_SHIFT    (0)       /* Bits 0-15: Reload value */
#define CTC_CTL1_RLVALUE_MASK     (0xffff << CTC_CTL1_RLVALUE_SHIFT)
#define CTC_CTL1_CKLIM_SHIFT      (16)      /* Bits 16-23: Trim base limit */
#define CTC_CTL1_CKLIM_MASK       (0xff << CTC_CTL1_CKLIM_SHIFT)
#define CTC_CTL1_REFPSC_SHIFT     (24)      /* Bits 24-26: Prescaler */
#define CTC_CTL1_REFPSC_MASK      (7 << CTC_CTL1_REFPSC_SHIFT)
#define CTC_CTL1_REFSEL_SHIFT     (28)      /* Bits 28-29: Reference */
#define CTC_CTL1_REFSEL_MASK      (3 << CTC_CTL1_REFSEL_SHIFT)
#  define CTC_CTL1_REFSEL_GPIO    (0 << CTC_CTL1_REFSEL_SHIFT) /* CTC_SYNC */
#  define CTC_CTL1_REFSEL_LXTAL   (1 << CTC_CTL1_REFSEL_SHIFT)
#define CTC_CTL1_REFPOL           (1 << 31) /* Falling edge */

/* Status register */

#define CTC_STAT_CKOKIF           (1 << 0)  /* Clock trim OK */
#define CTC_STAT_CKWARNIF         (1 << 1)  /* Clock trim warning */
#define CTC_STAT_ERRIF            (1 << 2)  /* Error */
#define CTC_STAT_EREFIF           (1 << 3)  /* Expect reference */
#define CTC_STAT_CKERR            (1 << 8)  /* Clock trim error */
#define CTC_STAT_REFMISS          (1 << 9)  /* Reference pulse missed */
#define CTC_STAT_TRIMERR          (1 << 10) /* Trim value overflow */
#define CTC_STAT_REFDIR           (1 << 15) /* Down-counting at the pulse */
#define CTC_STAT_REFCAP_SHIFT     (16)      /* Bits 16-31: Counter capture */
#define CTC_STAT_REFCAP_MASK      (0xffff << CTC_STAT_REFCAP_SHIFT)

/* Interrupt clear register */

#define CTC_INTC_CKOKIC           (1 << 0)
#define CTC_INTC_CKWARNIC         (1 << 1)
#define CTC_INTC_ERRIC            (1 << 2)  /* Also CKERR, REFMISS, TRIMERR */
#define CTC_INTC_EREFIC           (1 << 3)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CTC_H */
