/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_tli.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TLI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TLI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_TLI_SPSZ_OFFSET       0x0008  /* Synchronous pulse size */
#define GD32H7_TLI_BPSZ_OFFSET       0x000c  /* Back porch size */
#define GD32H7_TLI_ASZ_OFFSET        0x0010  /* Active size */
#define GD32H7_TLI_TSZ_OFFSET        0x0014  /* Total size */
#define GD32H7_TLI_CTL_OFFSET        0x0018  /* Control */
#define GD32H7_TLI_RL_OFFSET         0x0024  /* Reload layer */
#define GD32H7_TLI_BGC_OFFSET        0x002c  /* Background color */
#define GD32H7_TLI_INTEN_OFFSET      0x0034  /* Interrupt enable */
#define GD32H7_TLI_INTF_OFFSET       0x0038  /* Interrupt flags */
#define GD32H7_TLI_INTC_OFFSET       0x003c  /* Interrupt flag clear */
#define GD32H7_TLI_LM_OFFSET         0x0040  /* Line mark */
#define GD32H7_TLI_CPPOS_OFFSET      0x0044  /* Current pixel position */
#define GD32H7_TLI_STAT_OFFSET       0x0048  /* Status */

/* Layer registers, x = 0 or 1 */

#define GD32H7_TLI_LCTL_OFFSET(x)    (0x0084 + 0x80 * (x)) /* Control */
#define GD32H7_TLI_LHPOS_OFFSET(x)   (0x0088 + 0x80 * (x)) /* Horizontal position */
#define GD32H7_TLI_LVPOS_OFFSET(x)   (0x008c + 0x80 * (x)) /* Vertical position */
#define GD32H7_TLI_LCKEY_OFFSET(x)   (0x0090 + 0x80 * (x)) /* Color key */
#define GD32H7_TLI_LPPF_OFFSET(x)    (0x0094 + 0x80 * (x)) /* Pixel format */
#define GD32H7_TLI_LSA_OFFSET(x)     (0x0098 + 0x80 * (x)) /* Specified alpha */
#define GD32H7_TLI_LDC_OFFSET(x)     (0x009c + 0x80 * (x)) /* Default color */
#define GD32H7_TLI_LBLEND_OFFSET(x)  (0x00a0 + 0x80 * (x)) /* Blending */
#define GD32H7_TLI_LFBADDR_OFFSET(x) (0x00ac + 0x80 * (x)) /* Frame base address */
#define GD32H7_TLI_LFLLEN_OFFSET(x)  (0x00b0 + 0x80 * (x)) /* Frame line length */
#define GD32H7_TLI_LFTLN_OFFSET(x)   (0x00b4 + 0x80 * (x)) /* Frame total lines */
#define GD32H7_TLI_LLUT_OFFSET(x)    (0x00c4 + 0x80 * (x)) /* Look up table */

/* Register addresses *******************************************************/

#define GD32H7_TLI_SPSZ     (GD32H7_TLI_BASE + GD32H7_TLI_SPSZ_OFFSET)
#define GD32H7_TLI_BPSZ     (GD32H7_TLI_BASE + GD32H7_TLI_BPSZ_OFFSET)
#define GD32H7_TLI_ASZ      (GD32H7_TLI_BASE + GD32H7_TLI_ASZ_OFFSET)
#define GD32H7_TLI_TSZ      (GD32H7_TLI_BASE + GD32H7_TLI_TSZ_OFFSET)
#define GD32H7_TLI_CTL      (GD32H7_TLI_BASE + GD32H7_TLI_CTL_OFFSET)
#define GD32H7_TLI_RL       (GD32H7_TLI_BASE + GD32H7_TLI_RL_OFFSET)
#define GD32H7_TLI_BGC      (GD32H7_TLI_BASE + GD32H7_TLI_BGC_OFFSET)
#define GD32H7_TLI_INTEN    (GD32H7_TLI_BASE + GD32H7_TLI_INTEN_OFFSET)
#define GD32H7_TLI_INTF     (GD32H7_TLI_BASE + GD32H7_TLI_INTF_OFFSET)
#define GD32H7_TLI_INTC     (GD32H7_TLI_BASE + GD32H7_TLI_INTC_OFFSET)
#define GD32H7_TLI_LM       (GD32H7_TLI_BASE + GD32H7_TLI_LM_OFFSET)
#define GD32H7_TLI_CPPOS    (GD32H7_TLI_BASE + GD32H7_TLI_CPPOS_OFFSET)
#define GD32H7_TLI_STAT     (GD32H7_TLI_BASE + GD32H7_TLI_STAT_OFFSET)

#define GD32H7_TLI_LCTL(x) (GD32H7_TLI_BASE + GD32H7_TLI_LCTL_OFFSET(x))
#define GD32H7_TLI_LHPOS(x) (GD32H7_TLI_BASE + GD32H7_TLI_LHPOS_OFFSET(x))
#define GD32H7_TLI_LVPOS(x) (GD32H7_TLI_BASE + GD32H7_TLI_LVPOS_OFFSET(x))
#define GD32H7_TLI_LCKEY(x) (GD32H7_TLI_BASE + GD32H7_TLI_LCKEY_OFFSET(x))
#define GD32H7_TLI_LPPF(x) (GD32H7_TLI_BASE + GD32H7_TLI_LPPF_OFFSET(x))
#define GD32H7_TLI_LSA(x) (GD32H7_TLI_BASE + GD32H7_TLI_LSA_OFFSET(x))
#define GD32H7_TLI_LDC(x) (GD32H7_TLI_BASE + GD32H7_TLI_LDC_OFFSET(x))
#define GD32H7_TLI_LBLEND(x) (GD32H7_TLI_BASE + GD32H7_TLI_LBLEND_OFFSET(x))
#define GD32H7_TLI_LFBADDR(x) (GD32H7_TLI_BASE + GD32H7_TLI_LFBADDR_OFFSET(x))
#define GD32H7_TLI_LFLLEN(x) (GD32H7_TLI_BASE + GD32H7_TLI_LFLLEN_OFFSET(x))
#define GD32H7_TLI_LFTLN(x) (GD32H7_TLI_BASE + GD32H7_TLI_LFTLN_OFFSET(x))
#define GD32H7_TLI_LLUT(x) (GD32H7_TLI_BASE + GD32H7_TLI_LLUT_OFFSET(x))

/* Register bit definitions *************************************************/

/* Timing registers: accumulated horizontal (high half) and vertical (low
 * half) sizes, less one.  The layer window registers have the last position
 * in the high half and the first one in the low half.
 */

#define TLI_HALF_HIGH_SHIFT          (16)
#define TLI_HALF_LOW_SHIFT           (0)

/* Control register */

#define TLI_CTL_TLIEN                (1 << 0)  /* Bit 0: TLI enable */
#define TLI_CTL_DFEN                 (1 << 16) /* Bit 16: Dither enable */
#define TLI_CTL_CLKPS                (1 << 28) /* Bit 28: Inverted clock */
#define TLI_CTL_DEPS                 (1 << 29) /* Bit 29: Inverted DE */
#define TLI_CTL_VPPS                 (1 << 30) /* Bit 30: VS active high */
#define TLI_CTL_HPPS                 (1 << 31) /* Bit 31: HS active high */

/* Reload layer register */

#define TLI_RL_RQR                   (1 << 0)  /* Bit 0: Reload now */
#define TLI_RL_FBR                   (1 << 1)  /* Bit 1: Reload at blank */

/* Interrupt enable, flag and flag clear registers */

#define TLI_INT_LM                   (1 << 0)  /* Bit 0: Line mark */
#define TLI_INT_FE                   (1 << 1)  /* Bit 1: FIFO underrun */
#define TLI_INT_TE                   (1 << 2)  /* Bit 2: Transaction error */
#define TLI_INT_LCR                  (1 << 3)  /* Bit 3: Layer reloaded */

/* Layer control register */

#define TLI_LCTL_LEN                 (1 << 0)  /* Bit 0: Layer enable */
#define TLI_LCTL_CKEYEN              (1 << 1)  /* Bit 1: Color key enable */
#define TLI_LCTL_LUTEN               (1 << 4)  /* Bit 4: LUT enable */

/* Layer pixel format register */

#define TLI_LPPF_ARGB8888            (0)
#define TLI_LPPF_RGB888              (1)
#define TLI_LPPF_RGB565              (2)
#define TLI_LPPF_ARGB1555            (3)
#define TLI_LPPF_ARGB4444            (4)
#define TLI_LPPF_L8                  (5)
#define TLI_LPPF_AL44                (6)
#define TLI_LPPF_AL88                (7)

/* Layer specified alpha register */

#define TLI_LSA_OPAQUE               (0xff)

/* Layer blending register: pixel alpha x specified alpha for this layer and
 * its complement for what is below.
 */

#define TLI_LBLEND_PASA              (0x0607)

/* Layer frame line length register: the line length field takes 7 bytes
 * more than the length of the line.
 */

#define TLI_LFLLEN_STDOFF_SHIFT      (16)      /* Bits 16-29: Stride */
#define TLI_LFLLEN_FLL_SHIFT         (0)       /* Bits 0-13: Line length */
#define TLI_LFLLEN_FLL_EXTRA         (7)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_TLI_H */
