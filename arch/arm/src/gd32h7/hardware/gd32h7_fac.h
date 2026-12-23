/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_fac.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FAC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FAC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Filter arithmetic accelerator (FAC), the same on the GD32H73x/75x and the
 * GD32H77x/78x.  Every register is accessed by word.
 */

/* Register offsets *********************************************************/

#define GD32H7_FAC_X0BCFG_OFFSET  0x0000  /* X0 buffer configuration */
#define GD32H7_FAC_X1BCFG_OFFSET  0x0004  /* X1 buffer configuration */
#define GD32H7_FAC_YBCFG_OFFSET   0x0008  /* Y buffer configuration */
#define GD32H7_FAC_PARACFG_OFFSET 0x000c  /* Parameter configuration */
#define GD32H7_FAC_CTL_OFFSET     0x0010  /* Control */
#define GD32H7_FAC_STAT_OFFSET    0x0014  /* Status */
#define GD32H7_FAC_WDATA_OFFSET   0x0018  /* Write data */
#define GD32H7_FAC_RDATA_OFFSET   0x001c  /* Read data */

/* Register addresses *******************************************************/

#define GD32H7_FAC_X0BCFG         (GD32H7_FAC_BASE + GD32H7_FAC_X0BCFG_OFFSET)
#define GD32H7_FAC_X1BCFG         (GD32H7_FAC_BASE + GD32H7_FAC_X1BCFG_OFFSET)
#define GD32H7_FAC_YBCFG          (GD32H7_FAC_BASE + GD32H7_FAC_YBCFG_OFFSET)
#define GD32H7_FAC_PARACFG        (GD32H7_FAC_BASE + GD32H7_FAC_PARACFG_OFFSET)
#define GD32H7_FAC_CTL            (GD32H7_FAC_BASE + GD32H7_FAC_CTL_OFFSET)
#define GD32H7_FAC_STAT           (GD32H7_FAC_BASE + GD32H7_FAC_STAT_OFFSET)
#define GD32H7_FAC_WDATA          (GD32H7_FAC_BASE + GD32H7_FAC_WDATA_OFFSET)
#define GD32H7_FAC_RDATA          (GD32H7_FAC_BASE + GD32H7_FAC_RDATA_OFFSET)

/* Register bit definitions *************************************************/

/* Buffer configuration registers: base address and size in words, and the
 * watermark of the X0 full flag and of the Y empty flag (1 << WB words).
 */

#define FAC_BCFG_ADDR_SHIFT       (0)        /* Bits 0-7: Base address */
#define FAC_BCFG_ADDR_MASK        (0xff << FAC_BCFG_ADDR_SHIFT)
#  define FAC_BCFG_ADDR(n)        ((uint32_t)(n) << FAC_BCFG_ADDR_SHIFT)
#define FAC_BCFG_SIZE_SHIFT       (8)        /* Bits 8-15: Size */
#define FAC_BCFG_SIZE_MASK        (0xff << FAC_BCFG_SIZE_SHIFT)
#  define FAC_BCFG_SIZE(n)        ((uint32_t)(n) << FAC_BCFG_SIZE_SHIFT)
#define FAC_BCFG_WB_SHIFT         (24)       /* Bits 24-25: X0_WBFF, Y_WBEF */
#define FAC_BCFG_WB_MASK          (3 << FAC_BCFG_WB_SHIFT)
#  define FAC_BCFG_WB_1           (0 << FAC_BCFG_WB_SHIFT)
#  define FAC_BCFG_WB_2           (1 << FAC_BCFG_WB_SHIFT)
#  define FAC_BCFG_WB_4           (2 << FAC_BCFG_WB_SHIFT)
#  define FAC_BCFG_WB_8           (3 << FAC_BCFG_WB_SHIFT)

/* Parameter configuration register */

#define FAC_PARACFG_IPP_SHIFT     (0)        /* Bits 0-7: Parameter P */
#define FAC_PARACFG_IPP_MASK      (0xff << FAC_PARACFG_IPP_SHIFT)
#  define FAC_PARACFG_IPP(n)      ((uint32_t)(n) << FAC_PARACFG_IPP_SHIFT)
#define FAC_PARACFG_IPQ_SHIFT     (8)        /* Bits 8-15: Parameter Q */
#define FAC_PARACFG_IPQ_MASK      (0xff << FAC_PARACFG_IPQ_SHIFT)
#  define FAC_PARACFG_IPQ(n)      ((uint32_t)(n) << FAC_PARACFG_IPQ_SHIFT)
#define FAC_PARACFG_IPR_SHIFT     (16)       /* Bits 16-23: Parameter R */
#define FAC_PARACFG_IPR_MASK      (0xff << FAC_PARACFG_IPR_SHIFT)
#  define FAC_PARACFG_IPR(n)      ((uint32_t)(n) << FAC_PARACFG_IPR_SHIFT)
#define FAC_PARACFG_FUN_SHIFT     (24)       /* Bits 24-30: Function */
#define FAC_PARACFG_FUN_MASK      (0x7f << FAC_PARACFG_FUN_SHIFT)
#  define FAC_PARACFG_FUN_LOADX0  (1 << FAC_PARACFG_FUN_SHIFT)
#  define FAC_PARACFG_FUN_LOADX1  (2 << FAC_PARACFG_FUN_SHIFT)
#  define FAC_PARACFG_FUN_LOADY   (3 << FAC_PARACFG_FUN_SHIFT)
#  define FAC_PARACFG_FUN_FIR     (8 << FAC_PARACFG_FUN_SHIFT)
#  define FAC_PARACFG_FUN_IIR     (9 << FAC_PARACFG_FUN_SHIFT)
#define FAC_PARACFG_EXE           (1u << 31) /* Bit 31: Execute */

/* Control register */

#define FAC_CTL_RIE               (1 << 0)   /* Bit 0: Read interrupt */
#define FAC_CTL_WIE               (1 << 1)   /* Bit 1: Write interrupt */
#define FAC_CTL_OFEIE             (1 << 2)   /* Bit 2: Overflow interrupt */
#define FAC_CTL_UFEIE             (1 << 3)   /* Bit 3: Underflow interrupt */
#define FAC_CTL_STEIE             (1 << 4)   /* Bit 4: Saturation interrupt */
#define FAC_CTL_GSTEIE            (1 << 5)   /* Bit 5: Gain sat. interrupt */
#define FAC_CTL_DREN              (1 << 8)   /* Bit 8: DMA read request */
#define FAC_CTL_DWEN              (1 << 9)   /* Bit 9: DMA write request */
#define FAC_CTL_FLTEN             (1 << 14)  /* Bit 14: Floating point data */
#define FAC_CTL_CPEN              (1 << 15)  /* Bit 15: Clip the output */
#define FAC_CTL_RST               (1 << 16)  /* Bit 16: Reset the FAC unit */

/* Status register (reset value 0x00000001) */

#define FAC_STAT_YBEF             (1 << 0)   /* Bit 0: Y buffer empty */
#define FAC_STAT_X0BFF            (1 << 1)   /* Bit 1: X0 buffer full */
#define FAC_STAT_OFEF             (1 << 8)   /* Bit 8: Overflow error */
#define FAC_STAT_UFEF             (1 << 9)   /* Bit 9: Underflow error */
#define FAC_STAT_STEF             (1 << 10)  /* Bit 10: Saturation error */
#define FAC_STAT_GSTEF            (1 << 11)  /* Bit 11: Gain saturation */
#define FAC_STAT_ERRORS           (FAC_STAT_OFEF | FAC_STAT_UFEF | \
                                   FAC_STAT_STEF | FAC_STAT_GSTEF)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_FAC_H */
