/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_hpdf.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HPDF_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HPDF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The HPDF (high-performance digital filter) has 8 serial input channels
 * and 4 filters (User Manual Rev1.8, chapter 45).  The registers used here
 * are the same on the GD32H73x/75x and on the GD32H77x/78x; the latter adds
 * a sum threshold monitor at 0x13c-0x14c, not used.
 */

/* Register offsets *********************************************************/

/* Channel x registers, x = 0..7 */

#define GD32H7_HPDF_CHCTL_OFFSET(x)    (0x0000 + (x) * 0x20) /* Control */
#define GD32H7_HPDF_CHCFG0_OFFSET(x)   (0x0004 + (x) * 0x20) /* Config 0 */
#define GD32H7_HPDF_CHCFG1_OFFSET(x)   (0x0008 + (x) * 0x20) /* Config 1 */

/* Filter y registers, y = 0..3 */

#define GD32H7_HPDF_FLTCTL0_OFFSET(y)  (0x0100 + (y) * 0x80) /* Control 0 */
#define GD32H7_HPDF_FLTCTL1_OFFSET(y)  (0x0104 + (y) * 0x80) /* Control 1 */
#define GD32H7_HPDF_FLTSTAT_OFFSET(y)  (0x0108 + (y) * 0x80) /* Status */
#define GD32H7_HPDF_FLTINTC_OFFSET(y)  (0x010c + (y) * 0x80) /* Flag clear */
#define GD32H7_HPDF_FLTSFCFG_OFFSET(y) (0x0114 + (y) * 0x80) /* Sinc cfg */
#define GD32H7_HPDF_FLTRDATA_OFFSET(y) (0x011c + (y) * 0x80) /* Data */

/* Register addresses *******************************************************/

#define GD32H7_HPDF_CHCTL(x) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_CHCTL_OFFSET(x))
#define GD32H7_HPDF_CHCFG0(x) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_CHCFG0_OFFSET(x))
#define GD32H7_HPDF_CHCFG1(x) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_CHCFG1_OFFSET(x))
#define GD32H7_HPDF_FLTCTL0(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTCTL0_OFFSET(y))
#define GD32H7_HPDF_FLTCTL1(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTCTL1_OFFSET(y))
#define GD32H7_HPDF_FLTSTAT(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTSTAT_OFFSET(y))
#define GD32H7_HPDF_FLTINTC(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTINTC_OFFSET(y))
#define GD32H7_HPDF_FLTSFCFG(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTSFCFG_OFFSET(y))
#define GD32H7_HPDF_FLTRDATA(y) \
          (GD32H7_HPDF_BASE + GD32H7_HPDF_FLTRDATA_OFFSET(y))

/* Register bit definitions *************************************************/

/* Channel x control register.  CKOUTDIV, CKOUTDM, CKOUTSEL and HPDFEN only
 * exist in the register of channel 0.
 */

#define HPDF_CHCTL_SITYP_SHIFT         (0)       /* Serial interface type */
#define HPDF_CHCTL_SITYP_MASK          (3 << HPDF_CHCTL_SITYP_SHIFT)
#  define HPDF_CHCTL_SITYP_SPIRISING   (0 << HPDF_CHCTL_SITYP_SHIFT)
#  define HPDF_CHCTL_SITYP_SPIFALLING  (1 << HPDF_CHCTL_SITYP_SHIFT)
#define HPDF_CHCTL_SPICKSS_SHIFT       (2)       /* SPI clock source */
#define HPDF_CHCTL_SPICKSS_MASK        (3 << HPDF_CHCTL_SPICKSS_SHIFT)
#  define HPDF_CHCTL_SPICKSS_CKIN      (0 << HPDF_CHCTL_SPICKSS_SHIFT)
#  define HPDF_CHCTL_SPICKSS_CKOUT     (1 << HPDF_CHCTL_SPICKSS_SHIFT)
#define HPDF_CHCTL_MMEN                (1 << 5)  /* Malfunction monitor */
#define HPDF_CHCTL_CKLEN               (1 << 6)  /* Clock loss detector */
#define HPDF_CHCTL_CHEN                (1 << 7)  /* Channel enable */
#define HPDF_CHCTL_CHPINSEL            (1 << 8)  /* Pins of channel x + 1 */
#define HPDF_CHCTL_CMSD_SHIFT          (12)      /* Input data source */
#define HPDF_CHCTL_CMSD_MASK           (3 << HPDF_CHCTL_CMSD_SHIFT)
#define HPDF_CHCTL_DPM_SHIFT           (14)      /* Data packing mode */
#define HPDF_CHCTL_DPM_MASK            (3 << HPDF_CHCTL_DPM_SHIFT)
#define HPDF_CH0CTL_CKOUTDIV_SHIFT     (16)      /* CKOUT divider - 1 */
#define HPDF_CH0CTL_CKOUTDIV_MASK      (0xff << 16)
#  define HPDF_CH0CTL_CKOUTDIV(n)      (((n) - 1) << 16)
#define HPDF_CH0CTL_CKOUTDM            (1 << 29) /* CKOUT duty mode */
#define HPDF_CH0CTL_CKOUTSEL           (1 << 30) /* CKOUT from audio clock */
#define HPDF_CH0CTL_HPDFEN             (1 << 31) /* HPDF enable */

/* Channel x configuration register 0 */

#define HPDF_CHCFG0_DTRS_SHIFT         (3)       /* Data right shift */
#define HPDF_CHCFG0_DTRS_MASK          (0x1f << HPDF_CHCFG0_DTRS_SHIFT)
#  define HPDF_CHCFG0_DTRS(n)          ((n) << HPDF_CHCFG0_DTRS_SHIFT)
#define HPDF_CHCFG0_CALOFF_SHIFT       (8)       /* Calibration offset */
#define HPDF_CHCFG0_CALOFF_MASK        (0xffffff << 8)

/* Filter y control register 0 */

#define HPDF_FLTCTL0_FLTEN             (1 << 0)  /* Filter enable */
#define HPDF_FLTCTL0_SRCS              (1 << 17) /* Start conversions */
#define HPDF_FLTCTL0_RCCM              (1 << 18) /* Continuous mode */
#define HPDF_FLTCTL0_RCSYN             (1 << 19) /* Start with filter 0 */
#define HPDF_FLTCTL0_RCDMAEN           (1 << 21) /* DMA of regular data */
#define HPDF_FLTCTL0_RCS_SHIFT         (24)      /* Regular channel */
#define HPDF_FLTCTL0_RCS_MASK          (7 << HPDF_FLTCTL0_RCS_SHIFT)
#  define HPDF_FLTCTL0_RCS(n)          ((n) << HPDF_FLTCTL0_RCS_SHIFT)
#define HPDF_FLTCTL0_FAST              (1 << 29) /* Fast conversion mode */

/* Filter y status register */

#define HPDF_FLTSTAT_RCEF              (1 << 1)  /* Regular conversion end */
#define HPDF_FLTSTAT_RCDOF             (1 << 3)  /* Regular data overflow */
#define HPDF_FLTSTAT_RCPF              (1 << 14) /* Regular conversion busy */

/* Filter y interrupt flag clear register */

#define HPDF_FLTINTC_RCDOFC            (1 << 3)  /* Clear RCDOF */

/* Filter y sinc filter configuration register */

#define HPDF_FLTSFCFG_IOR_SHIFT        (0)       /* Integrator ratio - 1 */
#define HPDF_FLTSFCFG_IOR_MASK         (0xff << HPDF_FLTSFCFG_IOR_SHIFT)
#define HPDF_FLTSFCFG_SFOR_SHIFT       (16)      /* Sinc ratio - 1 */
#define HPDF_FLTSFCFG_SFOR_MASK        (0x3ff << HPDF_FLTSFCFG_SFOR_SHIFT)
#  define HPDF_FLTSFCFG_SFOR(n)        (((n) - 1) << HPDF_FLTSFCFG_SFOR_SHIFT)
#define HPDF_FLTSFCFG_SFO_SHIFT        (29)      /* Sinc filter order */
#define HPDF_FLTSFCFG_SFO_MASK         (7 << HPDF_FLTSFCFG_SFO_SHIFT)
#  define HPDF_FLTSFCFG_SFO_FASTSINC   (0 << HPDF_FLTSFCFG_SFO_SHIFT)
#  define HPDF_FLTSFCFG_SFO_SINC(n)    ((n) << HPDF_FLTSFCFG_SFO_SHIFT)

/* Filter y regular channel data register: 24-bit signed data in bits
 * 8-31.
 */

#define HPDF_FLTRDATA_RCCH_MASK        (7 << 0)  /* Channel converted */
#define HPDF_FLTRDATA_RCHPDT           (1 << 4)  /* Pending data */
#define HPDF_FLTRDATA_RDATA_MASK       (0xffffff << 8)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HPDF_H */
