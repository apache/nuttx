/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h73x_75x_efuse.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_EFUSE_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_EFUSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* EFUSE controller of the GD32H73x/75x line (GD32H73x_75x user manual,
 * chapter 4).  The efuse macro holds 512 bits for the user, the first 384
 * of them as five parameters; each parameter is loaded into its registers
 * at reset and is read and programmed through them.
 */

/* Register addresses */

#define GD32H7_EFUSE_CTL          (GD32H7_EFUSE_BASE + 0x0000)
#define GD32H7_EFUSE_ADDR         (GD32H7_EFUSE_BASE + 0x0004)
#define GD32H7_EFUSE_STAT         (GD32H7_EFUSE_BASE + 0x000c)
#define GD32H7_EFUSE_STATC        (GD32H7_EFUSE_BASE + 0x0010)
#define GD32H7_EFUSE_USER_CTL     (GD32H7_EFUSE_BASE + 0x0014)
#define GD32H7_EFUSE_MCU_RSV      (GD32H7_EFUSE_BASE + 0x0018)
#define GD32H7_EFUSE_DP(n)        (GD32H7_EFUSE_BASE + 0x001c + 4 * (n))
#define GD32H7_EFUSE_AES_KEY(n)   (GD32H7_EFUSE_BASE + 0x0024 + 4 * (n))
#define GD32H7_EFUSE_USER_DATA(n) (GD32H7_EFUSE_BASE + 0x0034 + 4 * (n))

/* The parameter registers follow each other in the order of the efuse:
 * the 32-bit word w of the efuse (efuse address 32 * w) is in the
 * register below.
 */

#define GD32H7_EFUSE_WORD(w)      (GD32H7_EFUSE_USER_CTL + 4 * (w))

/* Parameters: first 32-bit word and number of words */

#define EFUSE_USER_CTL_WORD       0   /* User control, efuse address 0 */
#define EFUSE_USER_CTL_NWORDS     1
#define EFUSE_MCU_RSV_WORD        1   /* MCU reserved, efuse address 32 */
#define EFUSE_MCU_RSV_NWORDS      1
#define EFUSE_DP_WORD             2   /* Debug password, efuse address 64 */
#define EFUSE_DP_NWORDS           2
#define EFUSE_AES_KEY_WORD        4   /* AES key, efuse address 128 */
#define EFUSE_AES_KEY_NWORDS      4
#define EFUSE_USER_DATA_WORD      8   /* User data, efuse address 256 */
#define EFUSE_USER_DATA_NWORDS    4
#define EFUSE_NWORDS              12  /* 384 bits */

/* CTL register */

#define EFUSE_CTL_EFSTR           (1 << 0)   /* Start an operation */
#define EFUSE_CTL_EFRW            (1 << 1)   /* 0: read, 1: program */
#define EFUSE_CTL_MPVEN           (1 << 15)  /* Monitor program voltage */
#define EFUSE_CTL_IAERRIE         (1 << 16)
#define EFUSE_CTL_PGIE            (1 << 17)
#define EFUSE_CTL_RDIE            (1 << 18)
#define EFUSE_CTL_PVIE            (1 << 19)
#define EFUSE_CTL_AES_KEY_CRC_SHIFT (24)     /* CRC-8 of the AES key */
#define EFUSE_CTL_AES_KEY_CRC_MASK  (0xff << EFUSE_CTL_AES_KEY_CRC_SHIFT)

/* ADDR register */

#define EFUSE_ADDR_EFADDR_SHIFT   (0)        /* Start bit of the efuse */
#define EFUSE_ADDR_EFADDR_MASK    (0x3ff << EFUSE_ADDR_EFADDR_SHIFT)
#define EFUSE_ADDR_EFSIZE_SHIFT   (10)       /* Size in bytes */
#define EFUSE_ADDR_EFSIZE_MASK    (0x1f << EFUSE_ADDR_EFSIZE_SHIFT)

/* STAT and STATC registers */

#define EFUSE_STAT_IAERRIF        (1 << 0)   /* Illegal access error */
#define EFUSE_STAT_PGIF           (1 << 1)   /* Program completed */
#define EFUSE_STAT_RDIF           (1 << 2)   /* Read completed */
#define EFUSE_STAT_PVIF           (1 << 3)   /* Program voltage error */
#define EFUSE_STAT_LDO_RDY        (1 << 4)   /* Efuse LDO ready */

#define EFUSE_STATC_IAERRIC       (1 << 0)
#define EFUSE_STATC_PGIC          (1 << 1)
#define EFUSE_STATC_RDIC          (1 << 2)
#define EFUSE_STATC_PVIC          (1 << 3)

/* USER_CTL register (bits 7:5 and 15:14 are reserved) */

#define EFUSE_USER_CTL_DPLK       (1 << 0)   /* Lock of EFUSE_DPx */
#define EFUSE_USER_CTL_SCRLK      (1 << 1)   /* Lock of bits 31:16 */
#define EFUSE_USER_CTL_UCLK       (1 << 2)   /* Lock of bits 15:0 */
#define EFUSE_USER_CTL_AESEN      (1 << 3)   /* AES decrypt, key lock */
#define EFUSE_USER_CTL_UDLK       (1 << 4)   /* Lock of EFUSE_USER_DATAx */
#define EFUSE_USER_CTL_NDBG_SHIFT (8)        /* Debug permission */
#define EFUSE_USER_CTL_NDBG_MASK  (3 << EFUSE_USER_CTL_NDBG_SHIFT)
#define EFUSE_USER_CTL_NDBG0      (1 << 8)   /* Secure JTAG or no debug */
#define EFUSE_USER_CTL_JTAGNSW    (1 << 10)  /* 0: SW, 1: JTAG */
#define EFUSE_USER_CTL_SPC_L      (1 << 11)
#define EFUSE_USER_CTL_SPC_H      (1 << 12)
#define EFUSE_USER_CTL_SCR        (1 << 13)  /* Secure mode */
#define EFUSE_USER_CTL_SCR_START_SHIFT (16)  /* Secure area, 32 KB blocks */
#define EFUSE_USER_CTL_SCR_START_MASK \
          (0xff << EFUSE_USER_CTL_SCR_START_SHIFT)
#define EFUSE_USER_CTL_SCR_END_SHIFT   (24)
#define EFUSE_USER_CTL_SCR_END_MASK    (0xff << EFUSE_USER_CTL_SCR_END_SHIFT)
#define EFUSE_USER_CTL_DEFINED    0xffff3f1f

/* MCU_RSV register (bits 5:1 are reserved) */

#define EFUSE_MCU_RSV_AESNCAU     (1 << 0)   /* Key not usable by the CAU */
#define EFUSE_MCU_RSV_DISLFI      (1 << 6)   /* Licensed firmware install */
#define EFUSE_MCU_RSV_VFIMG       (1 << 7)   /* Firmware image verification */
#define EFUSE_MCU_RSV_MCURSVLK    (1 << 8)   /* Lock of bits 15:0 */
#define EFUSE_MCU_RSV_DCRPLK      (1 << 9)   /* Lock of bits 31:16 */
#define EFUSE_MCU_RSV_MCU_RSV_SHIFT (10)     /* MCU reserved data */
#define EFUSE_MCU_RSV_MCU_RSV_MASK  (0x3f << EFUSE_MCU_RSV_MCU_RSV_SHIFT)
#define EFUSE_MCU_RSV_DCRP_START_SHIFT (16)  /* DCRP area, 32 KB blocks */
#define EFUSE_MCU_RSV_DCRP_START_MASK \
          (0xff << EFUSE_MCU_RSV_DCRP_START_SHIFT)
#define EFUSE_MCU_RSV_DCRP_END_SHIFT   (24)
#define EFUSE_MCU_RSV_DCRP_END_MASK    (0xff << EFUSE_MCU_RSV_DCRP_END_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_EFUSE_H */
