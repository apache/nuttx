/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_edout.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDOUT_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDOUT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Encoder divided output (EDOUT), the same on the GD32H73x/75x and the
 * GD32H77x/78x.
 */

/* Register offsets *********************************************************/

#define GD32H7_EDOUT_CTL_OFFSET    0x0000  /* Control */
#define GD32H7_EDOUT_ENABLE_OFFSET 0x0004  /* Enable */
#define GD32H7_EDOUT_LOC_OFFSET    0x0008  /* Location */
#define GD32H7_EDOUT_OCNT_OFFSET   0x000c  /* Output counter */
#define GD32H7_EDOUT_LCNT_OFFSET   0x0010  /* Location counter */
#define GD32H7_EDOUT_ZCR_OFFSET    0x0014  /* Z-phase configuration */

/* Register addresses *******************************************************/

#define GD32H7_EDOUT_CTL       (GD32H7_EDOUT_BASE + GD32H7_EDOUT_CTL_OFFSET)
#define GD32H7_EDOUT_ENABLE    (GD32H7_EDOUT_BASE + \
                                GD32H7_EDOUT_ENABLE_OFFSET)
#define GD32H7_EDOUT_LOC       (GD32H7_EDOUT_BASE + GD32H7_EDOUT_LOC_OFFSET)
#define GD32H7_EDOUT_OCNT      (GD32H7_EDOUT_BASE + GD32H7_EDOUT_OCNT_OFFSET)
#define GD32H7_EDOUT_LCNT      (GD32H7_EDOUT_BASE + GD32H7_EDOUT_LCNT_OFFSET)
#define GD32H7_EDOUT_ZCR       (GD32H7_EDOUT_BASE + GD32H7_EDOUT_ZCR_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define EDOUT_CTL_POL              (1 << 0)   /* Bit 0: B phase negative */

/* Enable register */

#define EDOUT_ENABLE_EDOUTEN       (1 << 0)   /* Bit 0: Enable EDOUT */

/* Location register: edges per turn - 1, taken when EDOUT is enabled */

#define EDOUT_LOC_LOCMAX_SHIFT     (0)        /* Bits 0-15: Max. location */
#define EDOUT_LOC_LOCMAX_MASK      (0xffff << EDOUT_LOC_LOCMAX_SHIFT)
#  define EDOUT_LOC_LOCMAX(n)      ((uint32_t)(n) << EDOUT_LOC_LOCMAX_SHIFT)
#define EDOUT_LOC_LOCMAX_MIN       0x000f     /* 16 edges per turn */
#define EDOUT_LOC_LOCMAX_STEP      4          /* Edges are a multiple of 4 */

/* Output counter register: edges (signed) and phase difference in PCLK
 * cycles for the next update period.
 */

#define EDOUT_OCNT_EDGC_SHIFT      (0)        /* Bits 0-15: Edge count */
#define EDOUT_OCNT_EDGC_MASK       (0xffff << EDOUT_OCNT_EDGC_SHIFT)
#  define EDOUT_OCNT_EDGC(n)       (((uint32_t)(n) & 0xffff) << \
                                    EDOUT_OCNT_EDGC_SHIFT)
#define EDOUT_OCNT_EDGC_MAX        32767
#define EDOUT_OCNT_PDC_SHIFT       (16)       /* Bits 16-31: Phase diff. */
#define EDOUT_OCNT_PDC_MASK        (0xffffu << EDOUT_OCNT_PDC_SHIFT)
#  define EDOUT_OCNT_PDC(n)        ((uint32_t)(n) << EDOUT_OCNT_PDC_SHIFT)
#define EDOUT_OCNT_PDC_MIN         2
#define EDOUT_OCNT_PDC_MAX         0xffff

/* Location counter register */

#define EDOUT_LCNT_LOCCNT_SHIFT    (0)        /* Bits 0-15: Location */
#define EDOUT_LCNT_LOCCNT_MASK     (0xffff << EDOUT_LCNT_LOCCNT_SHIFT)
#  define EDOUT_LCNT_LOCCNT(n)     ((uint32_t)(n) << EDOUT_LCNT_LOCCNT_SHIFT)

/* Z-phase configuration register, written while EDOUT is enabled */

#define EDOUT_ZCR_ZOSP_SHIFT       (0)        /* Bits 0-15: Start location */
#define EDOUT_ZCR_ZOSP_MASK        (0xffff << EDOUT_ZCR_ZOSP_SHIFT)
#  define EDOUT_ZCR_ZOSP(n)        ((uint32_t)(n) << EDOUT_ZCR_ZOSP_SHIFT)
#define EDOUT_ZCR_ZOWH_SHIFT       (16)       /* Bits 16-23: Width in edges */
#define EDOUT_ZCR_ZOWH_MASK        (0xff << EDOUT_ZCR_ZOWH_SHIFT)
#  define EDOUT_ZCR_ZOWH(n)        ((uint32_t)(n) << EDOUT_ZCR_ZOWH_SHIFT)
#define EDOUT_ZCR_ZOMD             (1 << 24)  /* Bit 24: Z by edge count */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EDOUT_H */
