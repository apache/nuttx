/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_tmu.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TMU_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TMU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_TMU_CS_OFFSET     0x0000  /* Control and status */
#define GD32H7_TMU_IDATA_OFFSET  0x0004  /* Input data */
#define GD32H7_TMU_ODATA_OFFSET  0x0008  /* Output data */

/* Register addresses *******************************************************/

#define GD32H7_TMU_CS            (GD32H7_TMU_BASE + GD32H7_TMU_CS_OFFSET)
#define GD32H7_TMU_IDATA         (GD32H7_TMU_BASE + GD32H7_TMU_IDATA_OFFSET)
#define GD32H7_TMU_ODATA         (GD32H7_TMU_BASE + GD32H7_TMU_ODATA_OFFSET)

/* Register bit definitions *************************************************/

/* Control and status register */

#define TMU_CS_MODE_SHIFT        (0)        /* Bits 0-3: Mode of operation */
#define TMU_CS_MODE_MASK         (15 << TMU_CS_MODE_SHIFT)
#  define TMU_CS_MODE(n)         ((uint32_t)(n) << TMU_CS_MODE_SHIFT)
#  define TMU_CS_MODE_COS        TMU_CS_MODE(0)  /* m * cos(theta) */
#  define TMU_CS_MODE_SIN        TMU_CS_MODE(1)  /* m * sin(theta) */
#  define TMU_CS_MODE_ATAN2      TMU_CS_MODE(2)  /* atan2(y, x) */
#  define TMU_CS_MODE_MODULUS    TMU_CS_MODE(3)  /* sqrt(x^2 + y^2) */
#  define TMU_CS_MODE_ATAN       TMU_CS_MODE(4)  /* atan(x) */
#  define TMU_CS_MODE_COSH       TMU_CS_MODE(5)  /* cosh(x) */
#  define TMU_CS_MODE_SINH       TMU_CS_MODE(6)  /* sinh(x) */
#  define TMU_CS_MODE_ATANH      TMU_CS_MODE(7)  /* atanh(x) */
#  define TMU_CS_MODE_LN         TMU_CS_MODE(8)  /* ln(x) */
#  define TMU_CS_MODE_SQRT       TMU_CS_MODE(9)  /* sqrt(x) */

#define TMU_CS_RESERVED_RESET    (0x50)     /* Bits 4-7 keep their reset value */
#define TMU_CS_FACTOR_SHIFT      (8)        /* Bits 8-10: Scaling factor 2^n */
#define TMU_CS_FACTOR_MASK       (7 << TMU_CS_FACTOR_SHIFT)
#  define TMU_CS_FACTOR(n)       ((uint32_t)(n) << TMU_CS_FACTOR_SHIFT)

#define TMU_CS_RIE               (1 << 16)  /* Bit 16: Result interrupt enable */
#define TMU_CS_RDEN              (1 << 17)  /* Bit 17: DMA read request enable */
#define TMU_CS_WDEN              (1 << 18)  /* Bit 18: DMA write request enable */
#define TMU_CS_ONUM              (1 << 19)  /* Bit 19: Two results to read */
#define TMU_CS_INUM              (1 << 20)  /* Bit 20: Two arguments to write */
#define TMU_CS_OWIDTH            (1 << 21)  /* Bit 21: Results in q1.15 */
#define TMU_CS_IWIDTH            (1 << 22)  /* Bit 22: Arguments in q1.15 */
#define TMU_CS_ENDF              (1 << 31)  /* Bit 31: End of operation */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TMU_H */
