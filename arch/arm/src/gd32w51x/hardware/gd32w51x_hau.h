/****************************************************************************
 * arch/arm/src/gd32w51x/hardware/gd32w51x_hau.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_HAU_H
#define __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_HAU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32w51x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32W51X_HAU_CTL_OFFSET     0x0000  /* Control register */
#define GD32W51X_HAU_DI_OFFSET      0x0004  /* Data input register */
#define GD32W51X_HAU_CFG_OFFSET     0x0008  /* Configuration register */
#define GD32W51X_HAU_DO0_OFFSET     0x000c  /* Data output register 0 */
#define GD32W51X_HAU_DO1_OFFSET     0x0010  /* Data output register 1 */
#define GD32W51X_HAU_DO2_OFFSET     0x0014  /* Data output register 2 */
#define GD32W51X_HAU_DO3_OFFSET     0x0018  /* Data output register 3 */
#define GD32W51X_HAU_DO4_OFFSET     0x001c  /* Data output register 4 */
#define GD32W51X_HAU_INTEN_OFFSET   0x0020  /* Interrupt enable register */
#define GD32W51X_HAU_STAT_OFFSET    0x0024  /* Status and flag register */
#define GD32W51X_HAU_DO5_OFFSET     0x0324  /* Data output register 5 */
#define GD32W51X_HAU_DO6_OFFSET     0x0328  /* Data output register 6 */
#define GD32W51X_HAU_DO7_OFFSET     0x032c  /* Data output register 7 */

/* Context switch registers HAU_CTXSn, n = 0..53 */

#define GD32W51X_HAU_CTXS_OFFSET(n) (0x00f8 + ((n) << 2))

/* Register addresses *******************************************************/

#define GD32W51X_HAU_CTL    (GD32W51X_HAU_BASE + GD32W51X_HAU_CTL_OFFSET)
#define GD32W51X_HAU_DI     (GD32W51X_HAU_BASE + GD32W51X_HAU_DI_OFFSET)
#define GD32W51X_HAU_CFG    (GD32W51X_HAU_BASE + GD32W51X_HAU_CFG_OFFSET)
#define GD32W51X_HAU_DO0    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO0_OFFSET)
#define GD32W51X_HAU_DO1    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO1_OFFSET)
#define GD32W51X_HAU_DO2    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO2_OFFSET)
#define GD32W51X_HAU_DO3    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO3_OFFSET)
#define GD32W51X_HAU_DO4    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO4_OFFSET)
#define GD32W51X_HAU_INTEN  (GD32W51X_HAU_BASE + GD32W51X_HAU_INTEN_OFFSET)
#define GD32W51X_HAU_STAT   (GD32W51X_HAU_BASE + GD32W51X_HAU_STAT_OFFSET)
#define GD32W51X_HAU_CTXS(n) (GD32W51X_HAU_BASE + GD32W51X_HAU_CTXS_OFFSET(n))
#define GD32W51X_HAU_DO5    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO5_OFFSET)
#define GD32W51X_HAU_DO6    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO6_OFFSET)
#define GD32W51X_HAU_DO7    (GD32W51X_HAU_BASE + GD32W51X_HAU_DO7_OFFSET)

/* Register bit definitions *************************************************/

/* Control register (HAU_CTL).  The algorithm is selected by two bits that
 * are not contiguous: ALGM[0] is bit 7 and ALGM[1] is bit 18.
 */

#define HAU_CTL_START                (1 << 2)  /* Start a new digest */
#define HAU_CTL_DMAE                 (1 << 3)  /* DMA enable */
#define HAU_CTL_DATAM_SHIFT          (4)       /* Bits 4-5: Data swapping */
#define HAU_CTL_DATAM_MASK           (3 << HAU_CTL_DATAM_SHIFT)
#  define HAU_CTL_DATAM_NONE         (0 << HAU_CTL_DATAM_SHIFT)
#  define HAU_CTL_DATAM_HALFWORD     (1 << HAU_CTL_DATAM_SHIFT)
#  define HAU_CTL_DATAM_BYTE         (2 << HAU_CTL_DATAM_SHIFT)
#  define HAU_CTL_DATAM_BIT          (3 << HAU_CTL_DATAM_SHIFT)
#define HAU_CTL_HMS                  (1 << 6)  /* 0: HASH, 1: HMAC mode */
#define HAU_CTL_ALGM0                (1 << 7)  /* Algorithm bit 0 */
#define HAU_CTL_NWIF_SHIFT           (8)       /* Bits 8-11: Words in FIFO */
#define HAU_CTL_NWIF_MASK            (15 << HAU_CTL_NWIF_SHIFT)
#define HAU_CTL_DINE                 (1 << 12) /* DI register not empty */
#define HAU_CTL_MDS                  (1 << 13) /* Multiple DMA selection */
#define HAU_CTL_KLM                  (1 << 16) /* HMAC key > 64 bytes */
#define HAU_CTL_ALGM1                (1 << 18) /* Algorithm bit 1 */
#define HAU_CTL_ALGM_MASK            (HAU_CTL_ALGM1 | HAU_CTL_ALGM0)
#  define HAU_CTL_ALGM_SHA1          (0)
#  define HAU_CTL_ALGM_MD5           (HAU_CTL_ALGM0)
#  define HAU_CTL_ALGM_SHA224        (HAU_CTL_ALGM1)
#  define HAU_CTL_ALGM_SHA256        (HAU_CTL_ALGM1 | HAU_CTL_ALGM0)

/* Configuration register (HAU_CFG) */

#define HAU_CFG_VBL_SHIFT            (0)       /* Bits 0-4: Valid bits */
#define HAU_CFG_VBL_MASK             (31 << HAU_CFG_VBL_SHIFT)
#  define HAU_CFG_VBL(n)             (((n) << HAU_CFG_VBL_SHIFT) & \
                                      HAU_CFG_VBL_MASK)
#define HAU_CFG_CALEN                (1 << 8)  /* Start the last digest */

/* Interrupt enable register (HAU_INTEN) */

#define HAU_INTEN_DIIE               (1 << 0)  /* Data input interrupt */
#define HAU_INTEN_CCIE               (1 << 1)  /* Calculation complete */

/* Status and flag register (HAU_STAT).  DIF and CCF are cleared by
 * writing 0; writing 1 has no effect.
 */

#define HAU_STAT_DIF                 (1 << 0)  /* Data input flag */
#define HAU_STAT_CCF                 (1 << 1)  /* Calculation complete */
#define HAU_STAT_DMAS                (1 << 2)  /* DMA status */
#define HAU_STAT_BUSY                (1 << 3)  /* Busy */

#endif /* __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_HAU_H */
