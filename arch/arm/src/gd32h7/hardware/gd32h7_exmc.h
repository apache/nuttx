/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_exmc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXMC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXMC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets (SDRAM controller) **************************************/

#define GD32H7_EXMC_SDCTL0_OFFSET    0x0140  /* Control register, device 0 */
#define GD32H7_EXMC_SDCTL1_OFFSET    0x0144  /* Control register, device 1 */
#define GD32H7_EXMC_SDTCFG0_OFFSET   0x0148  /* Timing register, device 0 */
#define GD32H7_EXMC_SDTCFG1_OFFSET   0x014c  /* Timing register, device 1 */
#define GD32H7_EXMC_SDCMD_OFFSET     0x0150  /* Command register */
#define GD32H7_EXMC_SDARI_OFFSET     0x0154  /* Auto-refresh interval */
#define GD32H7_EXMC_SDSTAT_OFFSET    0x0158  /* Status register */
#define GD32H7_EXMC_SDRSCTL_OFFSET   0x0180  /* Read sample control */

/* Register addresses *******************************************************/

#define GD32H7_EXMC_SDCTL0  (GD32H7_EXMC_BASE + GD32H7_EXMC_SDCTL0_OFFSET)
#define GD32H7_EXMC_SDCTL1  (GD32H7_EXMC_BASE + GD32H7_EXMC_SDCTL1_OFFSET)
#define GD32H7_EXMC_SDTCFG0 (GD32H7_EXMC_BASE + GD32H7_EXMC_SDTCFG0_OFFSET)
#define GD32H7_EXMC_SDTCFG1 (GD32H7_EXMC_BASE + GD32H7_EXMC_SDTCFG1_OFFSET)
#define GD32H7_EXMC_SDCMD   (GD32H7_EXMC_BASE + GD32H7_EXMC_SDCMD_OFFSET)
#define GD32H7_EXMC_SDARI   (GD32H7_EXMC_BASE + GD32H7_EXMC_SDARI_OFFSET)
#define GD32H7_EXMC_SDSTAT  (GD32H7_EXMC_BASE + GD32H7_EXMC_SDSTAT_OFFSET)
#define GD32H7_EXMC_SDRSCTL (GD32H7_EXMC_BASE + GD32H7_EXMC_SDRSCTL_OFFSET)

/* Register bit definitions *************************************************/

/* SDRAM control registers */

#define EXMC_SDCTL_CAW_SHIFT         (0)       /* Bits 0-1: Column address */
#define EXMC_SDCTL_CAW_MASK          (3 << EXMC_SDCTL_CAW_SHIFT)
#  define EXMC_SDCTL_CAW(n)          (((n) - 8) << EXMC_SDCTL_CAW_SHIFT)
#define EXMC_SDCTL_RAW_SHIFT         (2)       /* Bits 2-3: Row address */
#define EXMC_SDCTL_RAW_MASK          (3 << EXMC_SDCTL_RAW_SHIFT)
#  define EXMC_SDCTL_RAW(n)          (((n) - 11) << EXMC_SDCTL_RAW_SHIFT)
#define EXMC_SDCTL_SDW_SHIFT         (4)       /* Bits 4-5: Data bus width */
#define EXMC_SDCTL_SDW_MASK          (3 << EXMC_SDCTL_SDW_SHIFT)
#  define EXMC_SDCTL_SDW_8BIT        (0 << EXMC_SDCTL_SDW_SHIFT)
#  define EXMC_SDCTL_SDW_16BIT       (1 << EXMC_SDCTL_SDW_SHIFT)
#  define EXMC_SDCTL_SDW_32BIT       (2 << EXMC_SDCTL_SDW_SHIFT)
#define EXMC_SDCTL_NBK_4             (1 << 6)  /* Bit 6: Four banks */
#define EXMC_SDCTL_CL_SHIFT          (7)       /* Bits 7-8: CAS latency */
#define EXMC_SDCTL_CL_MASK           (3 << EXMC_SDCTL_CL_SHIFT)
#  define EXMC_SDCTL_CL(n)           ((n) << EXMC_SDCTL_CL_SHIFT)
#define EXMC_SDCTL_WPEN              (1 << 9)  /* Bit 9: Write protection */
#define EXMC_SDCTL_SDCLK_MASK        0x8c00    /* Bits 10-11 and 15 */
#  define EXMC_SDCTL_SDCLK_DIV2      0x0800    /* SDCLK = CK_EXMC / 2 */
#  define EXMC_SDCTL_SDCLK_DIV3      0x0c00    /* SDCLK = CK_EXMC / 3 */
#  define EXMC_SDCTL_SDCLK_DIV4      0x8800    /* SDCLK = CK_EXMC / 4 */
#  define EXMC_SDCTL_SDCLK_DIV5      0x8c00    /* SDCLK = CK_EXMC / 5 */
#define EXMC_SDCTL_BRSTRD            (1 << 12) /* Bit 12: Burst read */
#define EXMC_SDCTL_PIPED_SHIFT       (13)      /* Bits 13-14: Read pipe delay */
#define EXMC_SDCTL_PIPED_MASK        (3 << EXMC_SDCTL_PIPED_SHIFT)
#  define EXMC_SDCTL_PIPED(n)        ((n) << EXMC_SDCTL_PIPED_SHIFT)

/* Fields of EXMC_SDCTL0 that hold for both devices: reserved in
 * EXMC_SDCTL1.
 */

#define EXMC_SDCTL_COMMON_MASK       (EXMC_SDCTL_SDCLK_MASK | \
                                      EXMC_SDCTL_BRSTRD | \
                                      EXMC_SDCTL_PIPED_MASK)

/* SDRAM timing registers: n is a number of SDCLK cycles (1-16) */

#define EXMC_SDTCFG_LMRD(n)          (((n) - 1) << 0)  /* Load mode register */
#define EXMC_SDTCFG_XSRD(n)          (((n) - 1) << 4)  /* Exit self-refresh */
#define EXMC_SDTCFG_RASD(n)          (((n) - 1) << 8)  /* Row active time */
#define EXMC_SDTCFG_ARFD(n)          (((n) - 1) << 12) /* Row cycle, refresh */
#define EXMC_SDTCFG_WRD(n)           (((n) - 1) << 16) /* Write recovery */
#define EXMC_SDTCFG_RPD(n)           (((n) - 1) << 20) /* Row precharge */
#define EXMC_SDTCFG_RCD(n)           (((n) - 1) << 24) /* Row to column */

/* Fields of EXMC_SDTCFG0 that hold for both devices, programmed with the
 * timing of the slower one: reserved in EXMC_SDTCFG1.
 */

#define EXMC_SDTCFG_ARFD_MASK        (15 << 12)
#define EXMC_SDTCFG_WRD_MASK         (15 << 16)
#define EXMC_SDTCFG_RPD_MASK         (15 << 20)
#define EXMC_SDTCFG_COMMON_MASK      (EXMC_SDTCFG_ARFD_MASK | \
                                      EXMC_SDTCFG_WRD_MASK | \
                                      EXMC_SDTCFG_RPD_MASK)

/* SDRAM command register */

#define EXMC_SDCMD_CMD_SHIFT         (0)       /* Bits 0-2: Command */
#define EXMC_SDCMD_CMD_MASK          (7 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_NORMAL          (0 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_CLKEN           (1 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_PRECHARGE_ALL   (2 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_AUTOREFRESH     (3 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_LOAD_MODE       (4 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_SELF_REFRESH    (5 << EXMC_SDCMD_CMD_SHIFT)
#  define EXMC_SDCMD_POWER_DOWN      (6 << EXMC_SDCMD_CMD_SHIFT)
#define EXMC_SDCMD_DS1               (1 << 3)  /* Bit 3: Select device 1 */
#define EXMC_SDCMD_DS0               (1 << 4)  /* Bit 4: Select device 0 */
#define EXMC_SDCMD_NARF_SHIFT        (5)       /* Bits 5-8: Refresh cycles */
#define EXMC_SDCMD_NARF_MASK         (15 << EXMC_SDCMD_NARF_SHIFT)
#  define EXMC_SDCMD_NARF(n)         (((n) - 1) << EXMC_SDCMD_NARF_SHIFT)
#define EXMC_SDCMD_MRC_SHIFT         (9)       /* Bits 9-21: Mode register */
#define EXMC_SDCMD_MRC_MASK          (0x1fff << EXMC_SDCMD_MRC_SHIFT)
#  define EXMC_SDCMD_MRC(n)          ((n) << EXMC_SDCMD_MRC_SHIFT)

/* SDRAM auto-refresh interval register */

#define EXMC_SDARI_REC               (1 << 0)  /* Bit 0: Clear REIF */
#define EXMC_SDARI_ARINTV_SHIFT      (1)       /* Bits 1-13: Interval */
#define EXMC_SDARI_ARINTV_MASK       (0x1fff << EXMC_SDARI_ARINTV_SHIFT)
#define EXMC_SDARI_REIE              (1 << 14) /* Bit 14: Error interrupt */

/* SDRAM status register */

#define EXMC_SDSTAT_REIF             (1 << 0)  /* Bit 0: Refresh error */
#define EXMC_SDSTAT_STA0_SHIFT       (1)       /* Bits 1-2: Device 0 status */
#define EXMC_SDSTAT_STA0_MASK        (3 << EXMC_SDSTAT_STA0_SHIFT)
#define EXMC_SDSTAT_STA1_SHIFT       (3)       /* Bits 3-4: Device 1 status */
#define EXMC_SDSTAT_STA1_MASK        (3 << EXMC_SDSTAT_STA1_SHIFT)
#define EXMC_SDSTAT_NRDY             (1 << 5)  /* Bit 5: Not ready */

/* SDRAM mode register of the memory (JEDEC), sent with LOAD_MODE */

#define SDRAM_MODEREG_BL1            (0 << 0)  /* Burst length 1 */
#define SDRAM_MODEREG_SEQUENTIAL     (0 << 3)  /* Sequential bursts */
#define SDRAM_MODEREG_CL(n)          ((n) << 4)
#define SDRAM_MODEREG_WRITE_SINGLE   (1 << 9)  /* Single location writes */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_EXMC_H */
