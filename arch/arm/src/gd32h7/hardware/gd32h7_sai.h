/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_sai.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SAI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SAI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Each SAI (serial audio interface, User Manual Rev1.8, chapter 34) has two
 * audio blocks, B0 and B1.  The registers are the same on the
 * GD32H73x/75x and on the GD32H77x/78x.
 */

/* Register offsets *********************************************************/

#define GD32H7_SAI_SYNCFG_OFFSET     0x0000  /* Synchronize configuration */
#define GD32H7_SAI_PDMCTL_OFFSET     0x0044  /* PDM control */
#define GD32H7_SAI_PDMCFG_OFFSET     0x0048  /* PDM configuration */

/* Registers of audio block b (0 or 1) */

#define GD32H7_SAI_BLOCK_OFFSET(b)   (0x0020 * (b))

#define GD32H7_SAI_CFG0_OFFSET(b)    (0x0004 + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_CFG1_OFFSET(b)    (0x0008 + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_FCFG_OFFSET(b)    (0x000c + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_SCFG_OFFSET(b)    (0x0010 + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_INTEN_OFFSET(b)   (0x0014 + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_STAT_OFFSET(b)    (0x0018 + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_INTC_OFFSET(b)    (0x001c + GD32H7_SAI_BLOCK_OFFSET(b))
#define GD32H7_SAI_DATA_OFFSET(b)    (0x0020 + GD32H7_SAI_BLOCK_OFFSET(b))

/* Register bit definitions *************************************************/

/* SAI_BxCFG0, block configuration register 0 */

#define SAI_CFG0_OPTMOD_SHIFT        (0)        /* Bits 0-1: Operating mode */
#define SAI_CFG0_OPTMOD_MASK         (3 << SAI_CFG0_OPTMOD_SHIFT)
#  define SAI_CFG0_OPTMOD_MASTERTX   (0 << SAI_CFG0_OPTMOD_SHIFT)
#  define SAI_CFG0_OPTMOD_MASTERRX   (1 << SAI_CFG0_OPTMOD_SHIFT)
#  define SAI_CFG0_OPTMOD_SLAVETX    (2 << SAI_CFG0_OPTMOD_SHIFT)
#  define SAI_CFG0_OPTMOD_SLAVERX    (3 << SAI_CFG0_OPTMOD_SHIFT)
#define SAI_CFG0_PROT_SHIFT          (2)        /* Bits 2-3: Protocol */
#define SAI_CFG0_PROT_MASK           (3 << SAI_CFG0_PROT_SHIFT)
#  define SAI_CFG0_PROT_POLYMORPHIC  (0 << SAI_CFG0_PROT_SHIFT)
#  define SAI_CFG0_PROT_SPDIF        (1 << SAI_CFG0_PROT_SHIFT)
#  define SAI_CFG0_PROT_AC97         (2 << SAI_CFG0_PROT_SHIFT)
#define SAI_CFG0_DATAWD_SHIFT        (5)        /* Bits 5-7: Data width */
#define SAI_CFG0_DATAWD_MASK         (7 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_8BIT       (2 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_10BIT      (3 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_16BIT      (4 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_20BIT      (5 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_24BIT      (6 << SAI_CFG0_DATAWD_SHIFT)
#  define SAI_CFG0_DATAWD_32BIT      (7 << SAI_CFG0_DATAWD_SHIFT)
#define SAI_CFG0_SHIFTDIR            (1 << 8)   /* LSB first */
#define SAI_CFG0_SAMPEDGE            (1 << 9)   /* Sample on rising SCK */
#define SAI_CFG0_SYNCMOD_SHIFT       (10)       /* Bits 10-11: Sync mode */
#define SAI_CFG0_SYNCMOD_MASK        (3 << SAI_CFG0_SYNCMOD_SHIFT)
#  define SAI_CFG0_SYNCMOD_ASYNC     (0 << SAI_CFG0_SYNCMOD_SHIFT)
#  define SAI_CFG0_SYNCMOD_BLOCK     (1 << SAI_CFG0_SYNCMOD_SHIFT)
#  define SAI_CFG0_SYNCMOD_EXTERNAL  (2 << SAI_CFG0_SYNCMOD_SHIFT)
#define SAI_CFG0_MONO                (1 << 12)  /* Mono mode */
#define SAI_CFG0_ODRIV               (1 << 13)  /* Drive the outputs now */
#define SAI_CFG0_SAIEN               (1 << 16)  /* Block enable */
#define SAI_CFG0_DMAEN               (1 << 17)  /* DMA enable */
#define SAI_CFG0_BYPASS              (1 << 19)  /* Clock divider bypass */
#define SAI_CFG0_MDIV_SHIFT          (20)       /* Bits 20-25: MCLK divider */
#define SAI_CFG0_MDIV_MASK           (0x3f << SAI_CFG0_MDIV_SHIFT)
#  define SAI_CFG0_MDIV(n)           ((uint32_t)(n) << 20)
#define SAI_CFG0_MOSPR               (1 << 26)  /* MCLK = 512 * Ffs */
#define SAI_CFG0_MCLKEN              (1 << 27)  /* Master clock enable */

/* SAI_BxCFG1, block configuration register 1 */

#define SAI_CFG1_FFTH_SHIFT          (0)        /* Bits 0-2: FIFO threshold */
#define SAI_CFG1_FFTH_MASK           (7 << SAI_CFG1_FFTH_SHIFT)
#  define SAI_CFG1_FFTH_EMPTY        (0 << SAI_CFG1_FFTH_SHIFT)
#  define SAI_CFG1_FFTH_QUARTER      (1 << SAI_CFG1_FFTH_SHIFT)
#  define SAI_CFG1_FFTH_HALF         (2 << SAI_CFG1_FFTH_SHIFT)
#  define SAI_CFG1_FFTH_3QUARTER     (3 << SAI_CFG1_FFTH_SHIFT)
#  define SAI_CFG1_FFTH_FULL         (4 << SAI_CFG1_FFTH_SHIFT)
#define SAI_CFG1_FLUSH               (1 << 3)   /* FIFO flush */
#define SAI_CFG1_SDOM                (1 << 4)   /* Release SD in idle slots */
#define SAI_CFG1_MT                  (1 << 5)   /* Mute */
#define SAI_CFG1_MTVAL               (1 << 6)   /* Mute repeats last frame */
#define SAI_CFG1_MTFCNT_SHIFT        (7)        /* Bits 7-12: Mute count */
#define SAI_CFG1_MTFCNT_MASK         (0x3f << SAI_CFG1_MTFCNT_SHIFT)
#define SAI_CFG1_CPLMOD              (1 << 13)  /* 2's complement compander */
#define SAI_CFG1_CPAMOD_SHIFT        (14)       /* Bits 14-15: Compander */
#define SAI_CFG1_CPAMOD_MASK         (3 << SAI_CFG1_CPAMOD_SHIFT)

/* SAI_BxFCFG, frame configuration register */

#define SAI_FCFG_FWD_SHIFT           (0)        /* Bits 0-7: Frame width-1 */
#define SAI_FCFG_FWD_MASK            (0xff << SAI_FCFG_FWD_SHIFT)
#  define SAI_FCFG_FWD(n)            ((uint32_t)((n) - 1) << 0)
#define SAI_FCFG_FSAWD_SHIFT         (8)        /* Bits 8-14: FS width-1 */
#define SAI_FCFG_FSAWD_MASK          (0x7f << SAI_FCFG_FSAWD_SHIFT)
#  define SAI_FCFG_FSAWD(n)          ((uint32_t)((n) - 1) << 8)
#define SAI_FCFG_FSFUNC              (1 << 16)  /* FS marks the channel */
#define SAI_FCFG_FSPL                (1 << 17)  /* FS active high */
#define SAI_FCFG_FSOST               (1 << 18)  /* FS one bit early */

/* SAI_BxSCFG, slot configuration register */

#define SAI_SCFG_DATAOST_SHIFT       (0)        /* Bits 0-4: Data offset */
#define SAI_SCFG_DATAOST_MASK        (0x1f << SAI_SCFG_DATAOST_SHIFT)
#define SAI_SCFG_SLOTWD_SHIFT        (6)        /* Bits 6-7: Slot width */
#define SAI_SCFG_SLOTWD_MASK         (3 << SAI_SCFG_SLOTWD_SHIFT)
#  define SAI_SCFG_SLOTWD_DATA       (0 << SAI_SCFG_SLOTWD_SHIFT)
#  define SAI_SCFG_SLOTWD_16BIT      (1 << SAI_SCFG_SLOTWD_SHIFT)
#  define SAI_SCFG_SLOTWD_32BIT      (2 << SAI_SCFG_SLOTWD_SHIFT)
#define SAI_SCFG_SLOTNUM_SHIFT       (8)        /* Bits 8-11: Slots - 1 */
#define SAI_SCFG_SLOTNUM_MASK        (0xf << SAI_SCFG_SLOTNUM_SHIFT)
#  define SAI_SCFG_SLOTNUM(n)        ((uint32_t)((n) - 1) << 8)
#define SAI_SCFG_SLOTAV_SHIFT        (16)       /* Bits 16-31: Active slots */
#define SAI_SCFG_SLOTAV_MASK         (0xffff << SAI_SCFG_SLOTAV_SHIFT)
#  define SAI_SCFG_SLOTAV(m)         ((uint32_t)(m) << 16)

/* SAI_BxINTEN, SAI_BxSTAT and SAI_BxINTC, interrupt bits */

#define SAI_INT_OUERR                (1 << 0)   /* FIFO overrun or underrun */
#define SAI_INT_MTDET                (1 << 1)   /* Mute detection */
#define SAI_INT_ERRCK                (1 << 2)   /* Clock config error */
#define SAI_INT_FFREQ                (1 << 3)   /* FIFO request */
#define SAI_INT_ACNRDY               (1 << 4)   /* Audio codec not ready */
#define SAI_INT_FSADET               (1 << 5)   /* FS too early */
#define SAI_INT_FSPDET               (1 << 6)   /* FS too late */
#define SAI_INTC_ALL                 (0x77)     /* Every clearable flag */

#define SAI_STAT_FFSTAT_SHIFT        (16)       /* Bits 16-18: FIFO level */
#define SAI_STAT_FFSTAT_MASK         (7 << SAI_STAT_FFSTAT_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SAI_H */
