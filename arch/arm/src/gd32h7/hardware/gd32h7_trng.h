/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_trng.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRNG_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRNG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_TRNG_CTL_OFFSET    0x0000  /* Control register */
#define GD32H7_TRNG_STAT_OFFSET   0x0004  /* Status register */
#define GD32H7_TRNG_DATA_OFFSET   0x0008  /* Data register */
#define GD32H7_TRNG_HTCFG_OFFSET  0x0010  /* Health tests configuration */

/* Register addresses *******************************************************/

#define GD32H7_TRNG_CTL   (GD32H7_TRNG_BASE + GD32H7_TRNG_CTL_OFFSET)
#define GD32H7_TRNG_STAT  (GD32H7_TRNG_BASE + GD32H7_TRNG_STAT_OFFSET)
#define GD32H7_TRNG_DATA  (GD32H7_TRNG_BASE + GD32H7_TRNG_DATA_OFFSET)
#define GD32H7_TRNG_HTCFG (GD32H7_TRNG_BASE + GD32H7_TRNG_HTCFG_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define TRNG_CTL_TRNGEN              (1 << 2)  /* TRNG enable */
#define TRNG_CTL_IE                  (1 << 3)  /* Interrupt enable */
#define TRNG_CTL_MODSEL              (1 << 4)  /* 0: LFSR mode, 1: NIST mode */
#define TRNG_CTL_CED                 (1 << 5)  /* Clock error detection */
#define TRNG_CTL_RTEN                (1 << 7)  /* Replace test enable */
#define TRNG_CTL_INIT                (1 << 8)  /* Hash algorithm init */
#define TRNG_CTL_PPEN                (1 << 9)  /* Post-processing enable */
#define TRNG_CTL_CONDEN              (1 << 10) /* Conditioning enable */
#define TRNG_CTL_ALGO_SHIFT          (12)      /* Bits 12-13: Hash select */
#define TRNG_CTL_ALGO_MASK           (3 << TRNG_CTL_ALGO_SHIFT)
#define TRNG_CTL_OUTMOD              (1 << 14) /* Conditioning output width */
#define TRNG_CTL_INMOD               (1 << 15) /* Conditioning input width */
#define TRNG_CTL_CLKDIV_SHIFT        (16)      /* Bits 16-19: Clock divider */
#define TRNG_CTL_CLKDIV_MASK         (15 << TRNG_CTL_CLKDIV_SHIFT)
#define TRNG_CTL_NR_SHIFT            (24)      /* Bits 24-25: Analog power */
#define TRNG_CTL_NR_MASK             (3 << TRNG_CTL_NR_SHIFT)
#define TRNG_CTL_CONDRST             (1 << 30) /* Conditioning logic reset */
#define TRNG_CTL_LK                  (1 << 31) /* TRNG_CTL lock */

/* Status register */

#define TRNG_STAT_DRDY               (1 << 0)  /* Random data ready */
#define TRNG_STAT_CECS               (1 << 1)  /* Clock error status */
#define TRNG_STAT_SECS               (1 << 2)  /* Seed error current status */
#define TRNG_STAT_ERRSTA             (1 << 3)  /* NIST mode error status */
#define TRNG_STAT_CEIF               (1 << 5)  /* Clock error int flag */
#define TRNG_STAT_SEIF               (1 << 6)  /* Seed error interrupt flag */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TRNG_H */
