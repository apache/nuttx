/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_ospi.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_OSPI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_OSPI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* OSPI (GD32H73x_75x User Manual Rev1.8, chapter 29) and OSPI I/O manager
 * (OSPIM, chapter 28).  The GD32H77x/78x has the same registers at the same
 * offsets; the bits that differ are noted below.
 */

/* OSPI register offsets ****************************************************/

#define GD32H7_OSPI_CTL_OFFSET        0x0000  /* Control */
#define GD32H7_OSPI_DCFG0_OFFSET      0x0008  /* Device configuration 0 */
#define GD32H7_OSPI_DCFG1_OFFSET      0x000c  /* Device configuration 1 */
#define GD32H7_OSPI_STAT_OFFSET       0x0020  /* Status */
#define GD32H7_OSPI_STATC_OFFSET      0x0024  /* Status clear */
#define GD32H7_OSPI_DTLEN_OFFSET      0x0040  /* Data length */
#define GD32H7_OSPI_ADDR_OFFSET       0x0048  /* Address */
#define GD32H7_OSPI_DATA_OFFSET       0x0050  /* Data */
#define GD32H7_OSPI_STATMK_OFFSET     0x0080  /* Status mask */
#define GD32H7_OSPI_STATMATCH_OFFSET  0x0088  /* Status match */
#define GD32H7_OSPI_INTERVAL_OFFSET   0x0090  /* Interval */
#define GD32H7_OSPI_TCFG_OFFSET       0x0100  /* Transfer configuration */
#define GD32H7_OSPI_TIMCFG_OFFSET     0x0108  /* Timing configuration */
#define GD32H7_OSPI_INS_OFFSET        0x0110  /* Instruction */
#define GD32H7_OSPI_ALTE_OFFSET       0x0120  /* Alternate bytes */
#define GD32H7_OSPI_WPTCFG_OFFSET     0x0140  /* Wrap transfer config. */
#define GD32H7_OSPI_WPTIMCFG_OFFSET   0x0148  /* Wrap timing config. */
#define GD32H7_OSPI_WPINS_OFFSET      0x0150  /* Wrap instruction */
#define GD32H7_OSPI_WPALTE_OFFSET     0x0160  /* Wrap alternate bytes */
#define GD32H7_OSPI_WTCFG_OFFSET      0x0180  /* Write transfer config. */
#define GD32H7_OSPI_WTIMCFG_OFFSET    0x0188  /* Write timing config. */
#define GD32H7_OSPI_WINS_OFFSET       0x0190  /* Write instruction */
#define GD32H7_OSPI_WALTE_OFFSET      0x01a0  /* Write alternate bytes */

/* OSPI register addresses **************************************************/

#define GD32H7_OSPI_CTL(b)        ((b) + GD32H7_OSPI_CTL_OFFSET)
#define GD32H7_OSPI_DCFG0(b)      ((b) + GD32H7_OSPI_DCFG0_OFFSET)
#define GD32H7_OSPI_DCFG1(b)      ((b) + GD32H7_OSPI_DCFG1_OFFSET)
#define GD32H7_OSPI_STAT(b)       ((b) + GD32H7_OSPI_STAT_OFFSET)
#define GD32H7_OSPI_STATC(b)      ((b) + GD32H7_OSPI_STATC_OFFSET)
#define GD32H7_OSPI_DTLEN(b)      ((b) + GD32H7_OSPI_DTLEN_OFFSET)
#define GD32H7_OSPI_ADDR(b)       ((b) + GD32H7_OSPI_ADDR_OFFSET)
#define GD32H7_OSPI_DATA(b)       ((b) + GD32H7_OSPI_DATA_OFFSET)
#define GD32H7_OSPI_STATMK(b)     ((b) + GD32H7_OSPI_STATMK_OFFSET)
#define GD32H7_OSPI_STATMATCH(b)  ((b) + GD32H7_OSPI_STATMATCH_OFFSET)
#define GD32H7_OSPI_INTERVAL(b)   ((b) + GD32H7_OSPI_INTERVAL_OFFSET)
#define GD32H7_OSPI_TCFG(b)       ((b) + GD32H7_OSPI_TCFG_OFFSET)
#define GD32H7_OSPI_TIMCFG(b)     ((b) + GD32H7_OSPI_TIMCFG_OFFSET)
#define GD32H7_OSPI_INS(b)        ((b) + GD32H7_OSPI_INS_OFFSET)
#define GD32H7_OSPI_ALTE(b)       ((b) + GD32H7_OSPI_ALTE_OFFSET)
#define GD32H7_OSPI_WPTCFG(b)     ((b) + GD32H7_OSPI_WPTCFG_OFFSET)
#define GD32H7_OSPI_WPTIMCFG(b)   ((b) + GD32H7_OSPI_WPTIMCFG_OFFSET)
#define GD32H7_OSPI_WPINS(b)      ((b) + GD32H7_OSPI_WPINS_OFFSET)
#define GD32H7_OSPI_WPALTE(b)     ((b) + GD32H7_OSPI_WPALTE_OFFSET)
#define GD32H7_OSPI_WTCFG(b)      ((b) + GD32H7_OSPI_WTCFG_OFFSET)
#define GD32H7_OSPI_WTIMCFG(b)    ((b) + GD32H7_OSPI_WTIMCFG_OFFSET)
#define GD32H7_OSPI_WINS(b)       ((b) + GD32H7_OSPI_WINS_OFFSET)
#define GD32H7_OSPI_WALTE(b)      ((b) + GD32H7_OSPI_WALTE_OFFSET)

/* OSPI register bit definitions ********************************************/

/* Control register (CTL).  Cannot be written while STAT.BUSY is set.  There
 * is no abort bit.
 */

#define OSPI_CTL_OSPIEN               (1 << 0)   /* Bit 0: Enable */
#define OSPI_CTL_DMAEN                (1 << 2)   /* Bit 2: DMA enable */
#define OSPI_CTL_FTL_SHIFT            (8)        /* Bits 8-12: FIFO threshold */
#define OSPI_CTL_FTL_MASK             (0x1f << OSPI_CTL_FTL_SHIFT)
#  define OSPI_CTL_FTL(n)             ((((n) - 1) << OSPI_CTL_FTL_SHIFT) & \
                                       OSPI_CTL_FTL_MASK)
#define OSPI_CTL_TERRIE               (1 << 16)  /* Bit 16: Transfer error int. */
#define OSPI_CTL_TCIE                 (1 << 17)  /* Bit 17: Transfer complete int. */
#define OSPI_CTL_FTIE                 (1 << 18)  /* Bit 18: FIFO threshold int. */
#define OSPI_CTL_SMIE                 (1 << 19)  /* Bit 19: Status match int. */
#define OSPI_CTL_RCKDVMUX             (1 << 21)  /* Bit 21: Internal delay, not CPDM */
#define OSPI_CTL_SPS                  (1 << 22)  /* Bit 22: Polling stop on match */
#define OSPI_CTL_SPMOD                (1 << 23)  /* Bit 23: Polling OR match mode */
#define OSPI_CTL_FMOD_SHIFT           (28)       /* Bits 28-29: Functional mode */
#define OSPI_CTL_FMOD_MASK            (3 << OSPI_CTL_FMOD_SHIFT)
#  define OSPI_CTL_FMOD_IWRITE        (0 << OSPI_CTL_FMOD_SHIFT) /* Indirect write */
#  define OSPI_CTL_FMOD_IREAD         (1 << OSPI_CTL_FMOD_SHIFT) /* Indirect read */
#  define OSPI_CTL_FMOD_POLLING       (2 << OSPI_CTL_FMOD_SHIFT) /* Status polling */
#  define OSPI_CTL_FMOD_MMAP          (3 << OSPI_CTL_FMOD_SHIFT) /* Memory mapped */

/* Device configuration register 0 (DCFG0) */

#define OSPI_DCFG0_FRCK               (1 << 1)   /* Bit 1: SCK free running */
#define OSPI_DCFG0_RSCKDEN            (1 << 3)   /* Bit 3: Delayed sampling clock */
#define OSPI_DCFG0_CSHC_SHIFT         (8)        /* Bits 8-13: CS high cycles - 1 */
#define OSPI_DCFG0_CSHC_MASK          (0x3f << OSPI_DCFG0_CSHC_SHIFT)
#  define OSPI_DCFG0_CSHC(n)          ((((n) - 1) << OSPI_DCFG0_CSHC_SHIFT) & \
                                       OSPI_DCFG0_CSHC_MASK)
#define OSPI_DCFG0_MESZ_SHIFT         (16)       /* Bits 16-20: Memory size */
#define OSPI_DCFG0_MESZ_MASK          (0x1f << OSPI_DCFG0_MESZ_SHIFT)

/* Memory of 2^l2 bytes */

#  define OSPI_DCFG0_MESZ(l2)         ((((l2) - 1) << OSPI_DCFG0_MESZ_SHIFT) & \
                                       OSPI_DCFG0_MESZ_MASK)
#define OSPI_DCFG0_DTYSEL_SHIFT       (24)       /* Bits 24-26: Device type */
#define OSPI_DCFG0_DTYSEL_MASK        (7 << OSPI_DCFG0_DTYSEL_SHIFT)
#  define OSPI_DCFG0_DTYSEL_MICRON    (0 << OSPI_DCFG0_DTYSEL_SHIFT)
#  define OSPI_DCFG0_DTYSEL_MACRONIX  (1 << OSPI_DCFG0_DTYSEL_SHIFT)
#  define OSPI_DCFG0_DTYSEL_STANDARD  (2 << OSPI_DCFG0_DTYSEL_SHIFT)
#  define OSPI_DCFG0_DTYSEL_MXRAM     (3 << OSPI_DCFG0_DTYSEL_SHIFT)

/* Device configuration register 1 (DCFG1) */

#define OSPI_DCFG1_PSC_SHIFT          (0)        /* Bits 0-7: SCK = kernel/(PSC+1) */
#define OSPI_DCFG1_PSC_MASK           (0xff << OSPI_DCFG1_PSC_SHIFT)
#ifndef CONFIG_GD32H7_GD32H77X_78X
#  define OSPI_DCFG1_WPSZ_SHIFT       (16)       /* Bits 16-18: Wrap size */
#  define OSPI_DCFG1_WPSZ_MASK        (7 << OSPI_DCFG1_WPSZ_SHIFT)
#endif

/* Status register (STAT) and status clear register (STATC) */

#define OSPI_STAT_TERR                (1 << 0)   /* Bit 0: Transfer error */
#define OSPI_STAT_TC                  (1 << 1)   /* Bit 1: Transfer complete */
#define OSPI_STAT_FT                  (1 << 2)   /* Bit 2: FIFO threshold */
#define OSPI_STAT_SM                  (1 << 3)   /* Bit 3: Status match */
#define OSPI_STAT_BUSY                (1 << 5)   /* Bit 5: Busy */
#define OSPI_STAT_FL_SHIFT            (8)        /* Bits 8-13: FIFO level */
#define OSPI_STAT_FL_MASK             (0x3f << OSPI_STAT_FL_SHIFT)

#define OSPI_STATC_TERRC              (1 << 0)   /* Bit 0: Clear TERR */
#define OSPI_STATC_TCC                (1 << 1)   /* Bit 1: Clear TC */
#define OSPI_STATC_SMC                (1 << 3)   /* Bit 3: Clear SM */
#define OSPI_STATC_ALL                (OSPI_STATC_TERRC | OSPI_STATC_TCC | \
                                       OSPI_STATC_SMC)

/* Transfer configuration registers (TCFG, WPTCFG, WTCFG) */

#define OSPI_LINES_NONE               (0)        /* Phase absent */
#define OSPI_LINES_1                  (1)        /* Single line */
#define OSPI_LINES_2                  (2)        /* Two lines */
#define OSPI_LINES_4                  (3)        /* Four lines */
#define OSPI_LINES_8                  (4)        /* Eight lines */

#define OSPI_TCFG_IMOD_SHIFT          (0)        /* Bits 0-2: Instruction lines */
#define OSPI_TCFG_IMOD_MASK           (7 << OSPI_TCFG_IMOD_SHIFT)
#define OSPI_TCFG_INSSZ_SHIFT         (4)        /* Bits 4-5: Instr. bytes - 1 */
#define OSPI_TCFG_INSSZ_MASK          (3 << OSPI_TCFG_INSSZ_SHIFT)
#define OSPI_TCFG_ADDRMOD_SHIFT       (8)        /* Bits 8-10: Address lines */
#define OSPI_TCFG_ADDRMOD_MASK        (7 << OSPI_TCFG_ADDRMOD_SHIFT)
#define OSPI_TCFG_ADDRDTR             (1 << 11)  /* Bit 11: Address in DTR */
#define OSPI_TCFG_ADDRSZ_SHIFT        (12)       /* Bits 12-13: Address bytes - 1 */
#define OSPI_TCFG_ADDRSZ_MASK         (3 << OSPI_TCFG_ADDRSZ_SHIFT)
#define OSPI_TCFG_ALTEMOD_SHIFT       (16)       /* Bits 16-18: Alt. bytes lines */
#define OSPI_TCFG_ALTEMOD_MASK        (7 << OSPI_TCFG_ALTEMOD_SHIFT)
#define OSPI_TCFG_ABDTR               (1 << 19)  /* Bit 19: Alt. bytes in DTR */
#define OSPI_TCFG_ALTESZ_SHIFT        (20)       /* Bits 20-21: Alt. bytes - 1 */
#define OSPI_TCFG_ALTESZ_MASK         (3 << OSPI_TCFG_ALTESZ_SHIFT)
#define OSPI_TCFG_DATAMOD_SHIFT       (24)       /* Bits 24-26: Data lines */
#define OSPI_TCFG_DATAMOD_MASK        (7 << OSPI_TCFG_DATAMOD_SHIFT)
#define OSPI_TCFG_DADTR               (1 << 27)  /* Bit 27: Data in DTR */

/* Timing configuration register (TIMCFG).  WTIMCFG only has DUMYC.  DEHQC
 * is bit 27 in TIMCFG and bit 28 in WPTIMCFG on the GD32H73x/75x, and bit 28
 * in TIMCFG on the GD32H77x/78x, whose WPTIMCFG only has DUMYC.
 * OSPI_WPTIMCFG_READ_MASK has the bits of TIMCFG that a read frame repeats
 * in WPTIMCFG.
 */

#define OSPI_TIMCFG_DUMYC_SHIFT       (0)        /* Bits 0-4: Dummy cycles */
#define OSPI_TIMCFG_DUMYC_MASK        (0x1f << OSPI_TIMCFG_DUMYC_SHIFT)
#define OSPI_TIMCFG_SSAMPLE           (1 << 30)  /* Bit 30: Sample 1/2 cycle later */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define OSPI_TIMCFG_DEHQC           (1 << 28)  /* Bit 28: Hold 1/4 cycle */
#  define OSPI_WPTIMCFG_READ_MASK     OSPI_TIMCFG_DUMYC_MASK
#else
#  define OSPI_TIMCFG_DEHQC           (1 << 27)  /* Bit 27: Hold 1/4 cycle */
#  define OSPI_WPTIMCFG_DEHQC         (1 << 28)  /* Bit 28: Hold 1/4 cycle */
#  define OSPI_WPTIMCFG_READ_MASK     (OSPI_TIMCFG_DUMYC_MASK | \
                                       OSPI_TIMCFG_SSAMPLE)
#endif

/* OSPIM register offsets and addresses *************************************/

#define GD32H7_OSPIM_PCFG0_OFFSET     0x0004     /* Port 0 configuration */
#define GD32H7_OSPIM_PCFG1_OFFSET     0x0008     /* Port 1 configuration */

#define GD32H7_OSPIM_PCFG0  (GD32H7_OSPIM_BASE + GD32H7_OSPIM_PCFG0_OFFSET)
#define GD32H7_OSPIM_PCFG1  (GD32H7_OSPIM_BASE + GD32H7_OSPIM_PCFG1_OFFSET)

/* OSPIM port configuration registers (PCFG0, PCFG1).  Reset values:
 * 0x03010111 for port 0 (all from OSPI0), 0x07050333 for port 1 (all from
 * OSPI1).
 */

#define OSPIM_PCFG_SCKEN              (1 << 0)   /* Bit 0: Enable SCK */
#define OSPIM_PCFG_SRCPCK             (1 << 1)   /* Bit 1: SCK from OSPI1 */
#define OSPIM_PCFG_NCSEN              (1 << 8)   /* Bit 8: Enable CSN */
#define OSPIM_PCFG_SRCPCS             (1 << 9)   /* Bit 9: CSN from OSPI1 */
#define OSPIM_PCFG_POLEN              (1 << 16)  /* Bit 16: Enable IO[3:0] */
#define OSPIM_PCFG_SRCPLIO_SHIFT      (17)       /* Bits 17-18: IO[3:0] source */
#define OSPIM_PCFG_SRCPLIO_MASK       (3 << OSPIM_PCFG_SRCPLIO_SHIFT)
#define OSPIM_PCFG_POHEN              (1 << 24)  /* Bit 24: Enable IO[7:4] */
#define OSPIM_PCFG_SRCPHIO_SHIFT      (25)       /* Bits 25-26: IO[7:4] source */
#define OSPIM_PCFG_SRCPHIO_MASK       (3 << OSPIM_PCFG_SRCPHIO_SHIFT)

/* Sources of the IO groups */

#define OSPIM_SRC_OSPI0_IOLO          (0)        /* OSPI0_IO[3:0] */
#define OSPIM_SRC_OSPI0_IOHI          (1)        /* OSPI0_IO[7:4] */
#define OSPIM_SRC_OSPI1_IOLO          (2)        /* OSPI1_IO[3:0] */
#define OSPIM_SRC_OSPI1_IOHI          (3)        /* OSPI1_IO[7:4] */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_OSPI_H */
