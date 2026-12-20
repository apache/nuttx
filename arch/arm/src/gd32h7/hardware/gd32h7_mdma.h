/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_mdma.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDMA_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDMA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The master DMA (MDMA) has 16 channels and one interrupt.  It is the same
 * on the GD32H73x/75x and on the GD32H77x/78x.  Its AXI master port reaches
 * the AXI SRAM, the flash, the OSPI windows, the EXMC and, through the AHB
 * matrix, SRAM0/1 and the peripherals; its AHB master port reaches the ITCM
 * and the DTCM through the AHBS port of the Cortex-M7.
 */

#define GD32H7_MDMA_NCHANNELS           16

/* Register offsets *********************************************************/

#define GD32H7_MDMA_GINTF_OFFSET        0x0000  /* Global interrupt flags */

/* Channel n (n = 0..15) registers */

#define GD32H7_MDMA_CH_OFFSET(n)        (0x0040 + 0x40 * (n))
#define GD32H7_MDMA_CHSTAT0_OFFSET      0x0000  /* Status 0 */
#define GD32H7_MDMA_CHSTATC_OFFSET      0x0004  /* Status clear */
#define GD32H7_MDMA_CHSTAT1_OFFSET      0x0008  /* Status 1 (errors) */
#define GD32H7_MDMA_CHCTL0_OFFSET       0x000c  /* Control 0 */
#define GD32H7_MDMA_CHCFG_OFFSET        0x0010  /* Configuration */
#define GD32H7_MDMA_CHBTCFG_OFFSET      0x0014  /* Block transfer config. */
#define GD32H7_MDMA_CHSADDR_OFFSET      0x0018  /* Source address */
#define GD32H7_MDMA_CHDADDR_OFFSET      0x001c  /* Destination address */
#define GD32H7_MDMA_CHMBADDRU_OFFSET    0x0020  /* Multi-block addr. update */
#define GD32H7_MDMA_CHLADDR_OFFSET      0x0024  /* Link address */
#define GD32H7_MDMA_CHCTL1_OFFSET       0x0028  /* Control 1 */
#define GD32H7_MDMA_CHMADDR_OFFSET      0x0030  /* Mask address */
#define GD32H7_MDMA_CHMDATA_OFFSET      0x0034  /* Mask data */

/* Register addresses *******************************************************/

#define GD32H7_MDMA_GINTF \
  (GD32H7_MDMA_BASE + GD32H7_MDMA_GINTF_OFFSET)
#define GD32H7_MDMA_CHREG(n, o) \
  (GD32H7_MDMA_BASE + GD32H7_MDMA_CH_OFFSET(n) + (o))

/* Register bit definitions *************************************************/

/* Global interrupt flag register (GINTF): one bit per channel, set when an
 * enabled event of the channel is pending.
 */

#define MDMA_GINTF_GIF(n)               (1 << (n))

/* Channel status register 0 (CHxSTAT0) and status clear register
 * (CHxSTATC): the clear bits are at the same positions as the flags.
 */

#define MDMA_CHSTAT0_ERR                (1 << 0)  /* Transfer error */
#define MDMA_CHSTAT0_CHTCF              (1 << 1)  /* Channel transfer done */
#define MDMA_CHSTAT0_MBTCF              (1 << 2)  /* Multi-block done */
#define MDMA_CHSTAT0_BTCF               (1 << 3)  /* Block done */
#define MDMA_CHSTAT0_TCF                (1 << 4)  /* Buffer done */
#define MDMA_CHSTAT0_REQAF              (1 << 16) /* Request active */
#define MDMA_CHSTAT0_MASK               0x1f

/* Channel status register 1 (CHxSTAT1), cleared with the ERR flag */

#define MDMA_CHSTAT1_ERRADDR_SHIFT      (0)       /* Low bits of the addr. */
#define MDMA_CHSTAT1_ERRADDR_MASK       (0x7f << MDMA_CHSTAT1_ERRADDR_SHIFT)
#define MDMA_CHSTAT1_TERRD              (1 << 7)  /* Error on a write */
#define MDMA_CHSTAT1_LDTERR             (1 << 8)  /* Link data error */
#define MDMA_CHSTAT1_MDTERR             (1 << 9)  /* Mask data error */
#define MDMA_CHSTAT1_ASERR              (1 << 10) /* Address/size error */
#define MDMA_CHSTAT1_BZERR              (1 << 11) /* Block size error */

/* Channel control register 0 (CHxCTL0) */

#define MDMA_CHCTL0_CHEN                (1 << 0)  /* Channel enable */
#define MDMA_CHCTL0_ERRIE               (1 << 1)  /* Error int. */
#define MDMA_CHCTL0_CHTCIE              (1 << 2)  /* Channel done int. */
#define MDMA_CHCTL0_MBTCIE              (1 << 3)  /* Multi-block done int. */
#define MDMA_CHCTL0_BTCIE               (1 << 4)  /* Block done int. */
#define MDMA_CHCTL0_TCIE                (1 << 5)  /* Buffer done int. */
#define MDMA_CHCTL0_INT_MASK            (0x1f << 1)
#define MDMA_CHCTL0_PRIO_SHIFT          (6)       /* Software priority */
#define MDMA_CHCTL0_PRIO_MASK           (3 << MDMA_CHCTL0_PRIO_SHIFT)
#  define MDMA_CHCTL0_PRIO_LOW          (0 << MDMA_CHCTL0_PRIO_SHIFT)
#  define MDMA_CHCTL0_PRIO_MEDIUM       (1 << MDMA_CHCTL0_PRIO_SHIFT)
#  define MDMA_CHCTL0_PRIO_HIGH         (2 << MDMA_CHCTL0_PRIO_SHIFT)
#  define MDMA_CHCTL0_PRIO_ULTRA        (3 << MDMA_CHCTL0_PRIO_SHIFT)
#define MDMA_CHCTL0_SMODEN              (1 << 8)  /* Secure mode */
#define MDMA_CHCTL0_BES                 (1 << 12) /* Swap bytes in hwords */
#define MDMA_CHCTL0_HWES                (1 << 13) /* Swap hwords in words */
#define MDMA_CHCTL0_WES                 (1 << 14) /* Swap words in dwords */
#define MDMA_CHCTL0_SWREQ               (1 << 16) /* Software request */

/* Channel configuration register (CHxCFG) */

#define MDMA_CHCFG_SIMOD_SHIFT          (0)       /* Source address mode */
#define MDMA_CHCFG_SIMOD_MASK           (3 << MDMA_CHCFG_SIMOD_SHIFT)
#  define MDMA_CHCFG_SIMOD_FIXED        (0 << MDMA_CHCFG_SIMOD_SHIFT)
#  define MDMA_CHCFG_SIMOD_INC          (2 << MDMA_CHCFG_SIMOD_SHIFT)
#  define MDMA_CHCFG_SIMOD_DEC          (3 << MDMA_CHCFG_SIMOD_SHIFT)
#define MDMA_CHCFG_DIMOD_SHIFT          (2)       /* Dest. address mode */
#define MDMA_CHCFG_DIMOD_MASK           (3 << MDMA_CHCFG_DIMOD_SHIFT)
#  define MDMA_CHCFG_DIMOD_FIXED        (0 << MDMA_CHCFG_DIMOD_SHIFT)
#  define MDMA_CHCFG_DIMOD_INC          (2 << MDMA_CHCFG_DIMOD_SHIFT)
#  define MDMA_CHCFG_DIMOD_DEC          (3 << MDMA_CHCFG_DIMOD_SHIFT)
#define MDMA_CHCFG_SWIDTH_SHIFT         (4)       /* Source data size */
#define MDMA_CHCFG_SWIDTH_MASK          (3 << MDMA_CHCFG_SWIDTH_SHIFT)
#  define MDMA_CHCFG_SWIDTH_8BIT        (0 << MDMA_CHCFG_SWIDTH_SHIFT)
#  define MDMA_CHCFG_SWIDTH_16BIT       (1 << MDMA_CHCFG_SWIDTH_SHIFT)
#  define MDMA_CHCFG_SWIDTH_32BIT       (2 << MDMA_CHCFG_SWIDTH_SHIFT)
#  define MDMA_CHCFG_SWIDTH_64BIT       (3 << MDMA_CHCFG_SWIDTH_SHIFT)
#define MDMA_CHCFG_DWIDTH_SHIFT         (6)       /* Dest. data size */
#define MDMA_CHCFG_DWIDTH_MASK          (3 << MDMA_CHCFG_DWIDTH_SHIFT)
#  define MDMA_CHCFG_DWIDTH_8BIT        (0 << MDMA_CHCFG_DWIDTH_SHIFT)
#  define MDMA_CHCFG_DWIDTH_16BIT       (1 << MDMA_CHCFG_DWIDTH_SHIFT)
#  define MDMA_CHCFG_DWIDTH_32BIT       (2 << MDMA_CHCFG_DWIDTH_SHIFT)
#  define MDMA_CHCFG_DWIDTH_64BIT       (3 << MDMA_CHCFG_DWIDTH_SHIFT)
#define MDMA_CHCFG_SIOS_SHIFT           (8)       /* Source increment */
#define MDMA_CHCFG_SIOS_MASK            (3 << MDMA_CHCFG_SIOS_SHIFT)
#  define MDMA_CHCFG_SIOS_8BIT          (0 << MDMA_CHCFG_SIOS_SHIFT)
#  define MDMA_CHCFG_SIOS_16BIT         (1 << MDMA_CHCFG_SIOS_SHIFT)
#  define MDMA_CHCFG_SIOS_32BIT         (2 << MDMA_CHCFG_SIOS_SHIFT)
#  define MDMA_CHCFG_SIOS_64BIT         (3 << MDMA_CHCFG_SIOS_SHIFT)
#define MDMA_CHCFG_DIOS_SHIFT           (10)      /* Dest. increment */
#define MDMA_CHCFG_DIOS_MASK            (3 << MDMA_CHCFG_DIOS_SHIFT)
#  define MDMA_CHCFG_DIOS_8BIT          (0 << MDMA_CHCFG_DIOS_SHIFT)
#  define MDMA_CHCFG_DIOS_16BIT         (1 << MDMA_CHCFG_DIOS_SHIFT)
#  define MDMA_CHCFG_DIOS_32BIT         (2 << MDMA_CHCFG_DIOS_SHIFT)
#  define MDMA_CHCFG_DIOS_64BIT         (3 << MDMA_CHCFG_DIOS_SHIFT)
#define MDMA_CHCFG_SBURST_SHIFT         (12)      /* Source burst, beats */
#define MDMA_CHCFG_SBURST_MASK          (7 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST(n)          ((n) << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_SINGLE      (0 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_2           (1 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_4           (2 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_8           (3 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_16          (4 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_32          (5 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_64          (6 << MDMA_CHCFG_SBURST_SHIFT)
#  define MDMA_CHCFG_SBURST_128         (7 << MDMA_CHCFG_SBURST_SHIFT)
#define MDMA_CHCFG_DBURST_SHIFT         (15)      /* Dest. burst, beats */
#define MDMA_CHCFG_DBURST_MASK          (7 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST(n)          ((n) << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_SINGLE      (0 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_2           (1 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_4           (2 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_8           (3 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_16          (4 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_32          (5 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_64          (6 << MDMA_CHCFG_DBURST_SHIFT)
#  define MDMA_CHCFG_DBURST_128         (7 << MDMA_CHCFG_DBURST_SHIFT)
#define MDMA_CHCFG_BTLEN_SHIFT          (18)      /* Buffer length - 1 */
#define MDMA_CHCFG_BTLEN_MASK           (0x7f << MDMA_CHCFG_BTLEN_SHIFT)
#  define MDMA_CHCFG_BTLEN(n)           (((n) - 1) << MDMA_CHCFG_BTLEN_SHIFT)
#define MDMA_CHCFG_PKEN                 (1 << 25) /* Pack/unpack */
#define MDMA_CHCFG_PAMOD_SHIFT          (26)      /* Padding/alignment */
#define MDMA_CHCFG_PAMOD_MASK           (3 << MDMA_CHCFG_PAMOD_SHIFT)
#  define MDMA_CHCFG_PAMOD_RIGHT        (0 << MDMA_CHCFG_PAMOD_SHIFT)
#  define MDMA_CHCFG_PAMOD_RIGHT_SIGNED (1 << MDMA_CHCFG_PAMOD_SHIFT)
#  define MDMA_CHCFG_PAMOD_LEFT         (2 << MDMA_CHCFG_PAMOD_SHIFT)
#define MDMA_CHCFG_TRIGMOD_SHIFT        (28)      /* What a request moves */
#define MDMA_CHCFG_TRIGMOD_MASK         (3 << MDMA_CHCFG_TRIGMOD_SHIFT)
#  define MDMA_CHCFG_TRIGMOD_BUFFER     (0 << MDMA_CHCFG_TRIGMOD_SHIFT)
#  define MDMA_CHCFG_TRIGMOD_BLOCK      (1 << MDMA_CHCFG_TRIGMOD_SHIFT)
#  define MDMA_CHCFG_TRIGMOD_MBLOCK     (2 << MDMA_CHCFG_TRIGMOD_SHIFT)
#  define MDMA_CHCFG_TRIGMOD_LINK       (3 << MDMA_CHCFG_TRIGMOD_SHIFT)
#define MDMA_CHCFG_SWREQMOD             (1 << 30) /* Software requests only */
#define MDMA_CHCFG_BWMOD                (1 << 31) /* Bufferable write */

/* Channel block transfer configuration register (CHxBTCFG) */

#define MDMA_CHBTCFG_TBNUM_SHIFT        (0)       /* Bytes in the block */
#define MDMA_CHBTCFG_TBNUM_MASK         (0x1ffff << 0)
#define MDMA_CHBTCFG_TBNUM_MAX          65536
#define MDMA_CHBTCFG_SADDRUM            (1 << 18) /* Source update: minus */
#define MDMA_CHBTCFG_DADDRUM            (1 << 19) /* Dest. update: minus */
#define MDMA_CHBTCFG_BRNUM_SHIFT        (20)      /* Blocks left - 1 */
#define MDMA_CHBTCFG_BRNUM_MASK         (0xfff << MDMA_CHBTCFG_BRNUM_SHIFT)
#define MDMA_CHBTCFG_BRNUM_MAX          4095

/* Channel multi-block address update register (CHxMBADDRU) */

#define MDMA_CHMBADDRU_SADDRUV_SHIFT    (0)       /* Source update value */
#define MDMA_CHMBADDRU_SADDRUV_MASK \
  (0xffff << MDMA_CHMBADDRU_SADDRUV_SHIFT)
#define MDMA_CHMBADDRU_DADDRUV_SHIFT    (16)      /* Dest. update value */
#define MDMA_CHMBADDRU_DADDRUV_MASK \
  (0xffff << MDMA_CHMBADDRU_DADDRUV_SHIFT)

/* Channel control register 1 (CHxCTL1) */

#define MDMA_CHCTL1_TRIGSEL_SHIFT       (0)       /* Hardware request */
#define MDMA_CHCTL1_TRIGSEL_MASK        (0x3f << MDMA_CHCTL1_TRIGSEL_SHIFT)
#define MDMA_CHCTL1_SBSEL               (1 << 16) /* Source on the TCM port */
#define MDMA_CHCTL1_DBSEL               (1 << 17) /* Dest. on the TCM port */

/* Hardware requests (TRIGSEL) **********************************************/

/* DMAx channel y full transfer finish: 8 * x + y */

#define MDMA_TRIG_DMA0_CH(n)            (n)
#define MDMA_TRIG_DMA1_CH(n)            (8 + (n))
#define MDMA_TRIG_TLI_INT               16 /* Not on the GD32H75E */
#define MDMA_TRIG_OSPI0_FT              22 /* OSPI0 FIFO threshold */
#define MDMA_TRIG_OSPI0_TC              23 /* OSPI0 transfer complete */
#define MDMA_TRIG_IPA_CLUT              24 /* Not on the GD32H75E */
#define MDMA_TRIG_IPA_TC                25 /* Not on the GD32H75E */
#define MDMA_TRIG_IPA_TWM               26 /* Not on the GD32H75E */
#define MDMA_TRIG_SDIO0_DATA_END        29 /* Not on the GD32H75E */
#define MDMA_TRIG_SDIO0_BUF_END         30 /* Not on the GD32H75E */
#define MDMA_TRIG_SDIO0_CMD_END         31 /* Not on the GD32H75E */
#define MDMA_TRIG_OSPI1_FT              32 /* OSPI1 FIFO threshold */
#define MDMA_TRIG_OSPI1_TC              33 /* OSPI1 transfer complete */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDMA_H */
