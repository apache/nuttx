/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_rspdif.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RSPDIF_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RSPDIF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* RSPDIF, the S/PDIF receiver (User Manual Rev1.8, chapter 33).  The
 * registers are the same on the GD32H73x/75x and on the GD32H77x/78x.
 */

/* Register offsets *********************************************************/

#define GD32H7_RSPDIF_CTL_OFFSET     0x0000  /* Control */
#define GD32H7_RSPDIF_INTEN_OFFSET   0x0004  /* Interrupt enable */
#define GD32H7_RSPDIF_STAT_OFFSET    0x0008  /* Status */
#define GD32H7_RSPDIF_STATC_OFFSET   0x000c  /* Status flag clear */
#define GD32H7_RSPDIF_DATA_OFFSET    0x0010  /* Data */
#define GD32H7_RSPDIF_CHSTAT_OFFSET  0x0014  /* Channel status */
#define GD32H7_RSPDIF_DTH_OFFSET     0x0018  /* Data threshold */

/* Register addresses *******************************************************/

#define GD32H7_RSPDIF_CTL     (GD32H7_RSPDIF_BASE + GD32H7_RSPDIF_CTL_OFFSET)
#define GD32H7_RSPDIF_INTEN   (GD32H7_RSPDIF_BASE + \
                               GD32H7_RSPDIF_INTEN_OFFSET)
#define GD32H7_RSPDIF_STAT    (GD32H7_RSPDIF_BASE + GD32H7_RSPDIF_STAT_OFFSET)
#define GD32H7_RSPDIF_STATC   (GD32H7_RSPDIF_BASE + \
                               GD32H7_RSPDIF_STATC_OFFSET)
#define GD32H7_RSPDIF_DATA    (GD32H7_RSPDIF_BASE + GD32H7_RSPDIF_DATA_OFFSET)
#define GD32H7_RSPDIF_CHSTAT  (GD32H7_RSPDIF_BASE + \
                               GD32H7_RSPDIF_CHSTAT_OFFSET)
#define GD32H7_RSPDIF_DTH     (GD32H7_RSPDIF_BASE + GD32H7_RSPDIF_DTH_OFFSET)

/* Register bit definitions *************************************************/

/* RSPDIF_CTL, control register */

#define RSPDIF_CTL_RXCFG_SHIFT       (0)        /* Bits 0-1: State */
#define RSPDIF_CTL_RXCFG_MASK        (3 << RSPDIF_CTL_RXCFG_SHIFT)
#  define RSPDIF_CTL_RXCFG_IDLE      (0 << RSPDIF_CTL_RXCFG_SHIFT)
#  define RSPDIF_CTL_RXCFG_SYNC      (1 << RSPDIF_CTL_RXCFG_SHIFT)
#  define RSPDIF_CTL_RXCFG_RCV       (3 << RSPDIF_CTL_RXCFG_SHIFT)
#define RSPDIF_CTL_DMAREN            (1 << 2)   /* DMA of the data flow */
#define RSPDIF_CTL_RXSTEOMEN         (1 << 3)   /* Stereo mode */
#define RSPDIF_CTL_RXDF_SHIFT        (4)        /* Bits 4-5: Data format */
#define RSPDIF_CTL_RXDF_MASK         (3 << RSPDIF_CTL_RXDF_SHIFT)
#  define RSPDIF_CTL_RXDF_LSB        (0 << RSPDIF_CTL_RXDF_SHIFT)
#  define RSPDIF_CTL_RXDF_MSB        (1 << RSPDIF_CTL_RXDF_SHIFT)
#  define RSPDIF_CTL_RXDF_32BITS     (2 << RSPDIF_CTL_RXDF_SHIFT)
#define RSPDIF_CTL_PNCPEN            (1 << 6)   /* Do not copy P */
#define RSPDIF_CTL_VNCPEN            (1 << 7)   /* Do not copy V */
#define RSPDIF_CTL_CUNCPEN           (1 << 8)   /* Do not copy C and U */
#define RSPDIF_CTL_PTNCPEN           (1 << 9)   /* Do not copy preamble */
#define RSPDIF_CTL_DMACBEN           (1 << 10)  /* DMA of the control flow */
#define RSPDIF_CTL_CFCHSEL           (1 << 11)  /* C bits from channel B */
#define RSPDIF_CTL_MAXRT_SHIFT       (12)       /* Bits 12-13: Retries */
#define RSPDIF_CTL_MAXRT_MASK        (3 << RSPDIF_CTL_MAXRT_SHIFT)
#  define RSPDIF_CTL_MAXRT_NONE      (0 << RSPDIF_CTL_MAXRT_SHIFT)
#  define RSPDIF_CTL_MAXRT_3         (1 << RSPDIF_CTL_MAXRT_SHIFT)
#  define RSPDIF_CTL_MAXRT_15        (2 << RSPDIF_CTL_MAXRT_SHIFT)
#  define RSPDIF_CTL_MAXRT_63        (3 << RSPDIF_CTL_MAXRT_SHIFT)
#define RSPDIF_CTL_WFRXA             (1 << 14)  /* Wait for activity */
#define RSPDIF_CTL_RXCHSEL_SHIFT     (16)       /* Bits 16-18: Input */
#define RSPDIF_CTL_RXCHSEL_MASK      (7 << RSPDIF_CTL_RXCHSEL_SHIFT)
#  define RSPDIF_CTL_RXCHSEL(n)      ((n) << RSPDIF_CTL_RXCHSEL_SHIFT)
#define RSPDIF_CTL_SCKEN             (1 << 20)  /* Symbol clock enable */
#define RSPDIF_CTL_BKSCKEN           (1 << 21)  /* Backup symbol clock */

/* RSPDIF_INTEN, interrupt enable register */

#define RSPDIF_INTEN_RBNEIE          (1 << 0)   /* Data not empty */
#define RSPDIF_INTEN_CBNEIE          (1 << 1)   /* Channel status not empty */
#define RSPDIF_INTEN_PERRIE          (1 << 2)   /* Parity error */
#define RSPDIF_INTEN_RXORERRIE       (1 << 3)   /* Overrun error */
#define RSPDIF_INTEN_SYNDBIE         (1 << 4)   /* Block start detected */
#define RSPDIF_INTEN_SYNDOIE         (1 << 5)   /* Synchronization done */
#define RSPDIF_INTEN_RXDCERRIE       (1 << 6)   /* Decoding errors */

/* RSPDIF_STAT, status register */

#define RSPDIF_STAT_RBNE             (1 << 0)   /* Data not empty */
#define RSPDIF_STAT_CBNE             (1 << 1)   /* Channel status not empty */
#define RSPDIF_STAT_PERR             (1 << 2)   /* Parity error */
#define RSPDIF_STAT_RXORERR          (1 << 3)   /* Overrun error */
#define RSPDIF_STAT_SYNDB            (1 << 4)   /* Block start detected */
#define RSPDIF_STAT_SYNDO            (1 << 5)   /* Synchronization done */
#define RSPDIF_STAT_FRERR            (1 << 6)   /* Frame error */
#define RSPDIF_STAT_SYNERR           (1 << 7)   /* Synchronization error */
#define RSPDIF_STAT_TMOUTERR         (1 << 8)   /* Timeout error */
#define RSPDIF_STAT_DECERR           (RSPDIF_STAT_FRERR | \
                                      RSPDIF_STAT_SYNERR | \
                                      RSPDIF_STAT_TMOUTERR)
#define RSPDIF_STAT_CKCNT5_SHIFT     (16)       /* Bits 16-30: rspdif_ck
                                                 * cycles in 5 symbols */
#define RSPDIF_STAT_CKCNT5_MASK      (0x7fff << RSPDIF_STAT_CKCNT5_SHIFT)

/* RSPDIF_STATC, status flag clear register */

#define RSPDIF_STATC_PERRC           (1 << 2)   /* Clear PERR */
#define RSPDIF_STATC_RXORERRC        (1 << 3)   /* Clear RXORERR */
#define RSPDIF_STATC_SYNDBC          (1 << 4)   /* Clear SYNDB */
#define RSPDIF_STATC_SYNDOC          (1 << 5)   /* Clear SYNDO */

/* RSPDIF_DATA in the MSB format (RXDF 1, RSPDIF_DATA_F1) */

#define RSPDIF_DATAF1_P              (1 << 0)   /* Parity error */
#define RSPDIF_DATAF1_V              (1 << 1)   /* Validity bit */
#define RSPDIF_DATAF1_U              (1 << 2)   /* User bit */
#define RSPDIF_DATAF1_C              (1 << 3)   /* Channel status bit */
#define RSPDIF_DATAF1_PREF_SHIFT     (4)        /* Bits 4-5: Preamble */
#define RSPDIF_DATAF1_PREF_MASK      (3 << RSPDIF_DATAF1_PREF_SHIFT)
#  define RSPDIF_DATAF1_PREF_NONE    (0 << RSPDIF_DATAF1_PREF_SHIFT)
#  define RSPDIF_DATAF1_PREF_B       (1 << RSPDIF_DATAF1_PREF_SHIFT)
#  define RSPDIF_DATAF1_PREF_M       (2 << RSPDIF_DATAF1_PREF_SHIFT)
#  define RSPDIF_DATAF1_PREF_W       (3 << RSPDIF_DATAF1_PREF_SHIFT)
#define RSPDIF_DATAF1_DATA_SHIFT     (8)        /* Bits 8-31: Sample */
#define RSPDIF_DATAF1_DATA_MASK      (0xffffffu << RSPDIF_DATAF1_DATA_SHIFT)

/* RSPDIF_CHSTAT, channel status register */

#define RSPDIF_CHSTAT_USER_SHIFT     (0)        /* Bits 0-15: User bits */
#define RSPDIF_CHSTAT_USER_MASK      (0xffff << RSPDIF_CHSTAT_USER_SHIFT)
#define RSPDIF_CHSTAT_CHS_SHIFT      (16)       /* Bits 16-23: C bits */
#define RSPDIF_CHSTAT_CHS_MASK       (0xff << RSPDIF_CHSTAT_CHS_SHIFT)
#define RSPDIF_CHSTAT_SOB            (1 << 24)  /* Start of block */

/* RSPDIF_DTH, data threshold register */

#define RSPDIF_DTH_THHI_SHIFT        (0)        /* Bits 0-12: High */
#define RSPDIF_DTH_THHI_MASK         (0x1fff << RSPDIF_DTH_THHI_SHIFT)
#define RSPDIF_DTH_THLO_SHIFT        (16)       /* Bits 16-28: Low */
#define RSPDIF_DTH_THLO_MASK         (0x1fff << RSPDIF_DTH_THLO_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RSPDIF_H */
