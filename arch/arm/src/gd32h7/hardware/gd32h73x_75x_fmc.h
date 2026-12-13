/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h73x_75x_fmc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_FMC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_FMC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* FMC of the GD32H73x/75x line (gd32h73x_75x_fmc.h, V1.6.0) */

/* Register addresses */

#define GD32H7_FMC_KEY            (GD32H7_FMC_BASE + 0x0004)
#define GD32H7_FMC_OBKEY          (GD32H7_FMC_BASE + 0x0008)
#define GD32H7_FMC_CTL            (GD32H7_FMC_BASE + 0x000c)
#define GD32H7_FMC_STAT           (GD32H7_FMC_BASE + 0x0010)
#define GD32H7_FMC_ADDR           (GD32H7_FMC_BASE + 0x0014)
#define GD32H7_FMC_OBCTL          (GD32H7_FMC_BASE + 0x0018)
#define GD32H7_FMC_OBSTAT0_EFT    (GD32H7_FMC_BASE + 0x001c)
#define GD32H7_FMC_OBSTAT0_MDF    (GD32H7_FMC_BASE + 0x0020)
#define GD32H7_FMC_DCRPADDR_EFT   (GD32H7_FMC_BASE + 0x0028)
#define GD32H7_FMC_DCRPADDR_MDF   (GD32H7_FMC_BASE + 0x002c)
#define GD32H7_FMC_SCRADDR_EFT    (GD32H7_FMC_BASE + 0x0030)
#define GD32H7_FMC_SCRADDR_MDF    (GD32H7_FMC_BASE + 0x0034)
#define GD32H7_FMC_WP_EFT         (GD32H7_FMC_BASE + 0x0038)
#define GD32H7_FMC_WP_MDF         (GD32H7_FMC_BASE + 0x003c)
#define GD32H7_FMC_BTADDR_EFT     (GD32H7_FMC_BASE + 0x0040)
#define GD32H7_FMC_BTADDR_MDF     (GD32H7_FMC_BASE + 0x0044)
#define GD32H7_FMC_OBSTAT1_EFT    (GD32H7_FMC_BASE + 0x0050)
#define GD32H7_FMC_OBSTAT1_MDF    (GD32H7_FMC_BASE + 0x0054)
#define GD32H7_FMC_NODEC          (GD32H7_FMC_BASE + 0x0060)
#define GD32H7_FMC_ECCADDR        (GD32H7_FMC_BASE + 0x0064)
#define GD32H7_FMC_AESIV0_EFT     (GD32H7_FMC_BASE + 0x0068)
#define GD32H7_FMC_AESIV1_EFT     (GD32H7_FMC_BASE + 0x006c)
#define GD32H7_FMC_AESIV2_EFT     (GD32H7_FMC_BASE + 0x0070)
#define GD32H7_FMC_AESIV0_MDF     (GD32H7_FMC_BASE + 0x0074)
#define GD32H7_FMC_AESIV1_MDF     (GD32H7_FMC_BASE + 0x0078)
#define GD32H7_FMC_AESIV2_MDF     (GD32H7_FMC_BASE + 0x007c)
#define GD32H7_FMC_PID0           (GD32H7_FMC_BASE + 0x0100)
#define GD32H7_FMC_PID1           (GD32H7_FMC_BASE + 0x0104)

/* KEY register */

#define FMC_KEY_KEY_SHIFT               (0)
#define FMC_KEY_KEY_MASK                (0xffffffff << FMC_KEY_KEY_SHIFT)

/* OBKEY register */

#define FMC_OBKEY_OBKEY_SHIFT           (0)
#define FMC_OBKEY_OBKEY_MASK            (0xffffffff << FMC_OBKEY_OBKEY_SHIFT)

/* CTL register */

#define FMC_CTL_LK                      (1 << 0)    /* FMC_CTL lock bit */
#define FMC_CTL_PG                      (1 << 1)
#define FMC_CTL_SER                     (1 << 2)
#define FMC_CTL_MER                     (1 << 3)
#define FMC_CTL_PGCHEN                  (1 << 4)
#define FMC_CTL_START                   (1 << 7)
#define FMC_CTL_ENDIE                   (1 << 16)
#define FMC_CTL_WPERRIE                 (1 << 17)
#define FMC_CTL_PGSERRIE                (1 << 18)
#define FMC_CTL_RPERRIE                 (1 << 23)
#define FMC_CTL_RSERRIE                 (1 << 24)
#define FMC_CTL_ECCCORIE                (1 << 25)
#define FMC_CTL_ECCDETIE                (1 << 26)

/* STAT register */

#define FMC_STAT_BUSY                   (1 << 0)    /* Flash busy flag bit */
#define FMC_STAT_ENDF                   (1 << 16)
#define FMC_STAT_WPERR                  (1 << 17)
#define FMC_STAT_PGSERR                 (1 << 18)
#define FMC_STAT_RPERR                  (1 << 23)
#define FMC_STAT_RSERR                  (1 << 24)
#define FMC_STAT_ECCCOR                 (1 << 25)
#define FMC_STAT_ECCDET                 (1 << 26)
#define FMC_STAT_OBMERR                 (1 << 30)
#define FMC_STAT_FECCF                  (1 << 31)

/* ADDR register */

#define FMC_ADDR_ADDR_SHIFT             (0)
#define FMC_ADDR_ADDR_MASK              (0xffffffff << FMC_ADDR_ADDR_SHIFT)

/* OBCTL register */

#define FMC_OBCTL_OBLK                  (1 << 0)    /* FMC_OBCTL lock bit */
#define FMC_OBCTL_OBSTART               (1 << 1)
#define FMC_OBCTL_OBMERRIE              (1 << 30)

/* OBSTAT0_EFT register */

#define FMC_OBSTAT0_EFT_BOR_TH_SHIFT    (2)
#define FMC_OBSTAT0_EFT_BOR_TH_MASK     (0x3 << FMC_OBSTAT0_EFT_BOR_TH_SHIFT)
#define FMC_OBSTAT0_EFT_NWDG_HW         (1 << 4)
#define FMC_OBSTAT0_EFT_NRST_DPSLP      (1 << 6)
#define FMC_OBSTAT0_EFT_NRST_STDBY      (1 << 7)
#define FMC_OBSTAT0_EFT_SPC_SHIFT       (8)
#define FMC_OBSTAT0_EFT_SPC_MASK        (0xff << FMC_OBSTAT0_EFT_SPC_SHIFT)
#define FMC_OBSTAT0_EFT_FWDGSPD_DPSLP   (1 << 17)
#define FMC_OBSTAT0_EFT_FWDGSPD_STDBY   (1 << 18)
#define FMC_OBSTAT0_EFT_SCR             (1 << 21)
#define FMC_OBSTAT0_EFT_ITCMECCEN       (1 << 22)
#define FMC_OBSTAT0_EFT_DTCM0ECCEN      (1 << 23)
#define FMC_OBSTAT0_EFT_DTCM1ECCEN      (1 << 24)
#define FMC_OBSTAT0_EFT_IOSPDOPEN       (1 << 29)

/* OBSTAT0_MDF register */

#define FMC_OBSTAT0_MDF_BOR_TH_SHIFT    (2)
#define FMC_OBSTAT0_MDF_BOR_TH_MASK     (0x3 << FMC_OBSTAT0_MDF_BOR_TH_SHIFT)
#define FMC_OBSTAT0_MDF_NWDG_HW         (1 << 4)
#define FMC_OBSTAT0_MDF_NRST_DPSLP      (1 << 6)
#define FMC_OBSTAT0_MDF_NRST_STDBY      (1 << 7)
#define FMC_OBSTAT0_MDF_SPC_SHIFT       (8)
#define FMC_OBSTAT0_MDF_SPC_MASK        (0xff << FMC_OBSTAT0_MDF_SPC_SHIFT)
#define FMC_OBSTAT0_MDF_FWDGSPD_DPSLP   (1 << 17)
#define FMC_OBSTAT0_MDF_FWDGSPD_STDBY   (1 << 18)
#define FMC_OBSTAT0_MDF_SCR             (1 << 21)
#define FMC_OBSTAT0_MDF_ITCMECCEN       (1 << 22)
#define FMC_OBSTAT0_MDF_DTCM0ECCEN      (1 << 23)
#define FMC_OBSTAT0_MDF_DTCM1ECCEN      (1 << 24)
#define FMC_OBSTAT0_MDF_IOSPDOPEN       (1 << 29)

/* DCRPADDR_EFT register */

#define FMC_DCRPADDR_EFT_DCRP_AREA_START_SHIFT (0)
#define FMC_DCRPADDR_EFT_DCRP_AREA_START_MASK \
          (0x7ff << FMC_DCRPADDR_EFT_DCRP_AREA_START_SHIFT)
#define FMC_DCRPADDR_EFT_DCRP_AREA_END_SHIFT (16)
#define FMC_DCRPADDR_EFT_DCRP_AREA_END_MASK \
          (0x7ff << FMC_DCRPADDR_EFT_DCRP_AREA_END_SHIFT)
#define FMC_DCRPADDR_EFT_DCRP_EREN      (1 << 31)

/* DCRPADDR_MDF register */

#define FMC_DCRPADDR_MDF_DCRP_AREA_START_SHIFT (0)
#define FMC_DCRPADDR_MDF_DCRP_AREA_START_MASK \
          (0x7ff << FMC_DCRPADDR_MDF_DCRP_AREA_START_SHIFT)
#define FMC_DCRPADDR_MDF_DCRP_AREA_END_SHIFT (16)
#define FMC_DCRPADDR_MDF_DCRP_AREA_END_MASK \
          (0x7ff << FMC_DCRPADDR_MDF_DCRP_AREA_END_SHIFT)
#define FMC_DCRPADDR_MDF_DCRP_EREN      (1 << 31)

/* SCRADDR_EFT register */

#define FMC_SCRADDR_EFT_SCR_AREA_START_SHIFT (0)
#define FMC_SCRADDR_EFT_SCR_AREA_START_MASK \
          (0x7ff << FMC_SCRADDR_EFT_SCR_AREA_START_SHIFT)
#define FMC_SCRADDR_EFT_SCR_AREA_END_SHIFT (16)
#define FMC_SCRADDR_EFT_SCR_AREA_END_MASK \
          (0x7ff << FMC_SCRADDR_EFT_SCR_AREA_END_SHIFT)
#define FMC_SCRADDR_EFT_SCR_EREN        (1 << 31)

/* SCRADDR_MDF register */

#define FMC_SCRADDR_MDF_SCR_AREA_START_SHIFT (0)
#define FMC_SCRADDR_MDF_SCR_AREA_START_MASK \
          (0x7ff << FMC_SCRADDR_MDF_SCR_AREA_START_SHIFT)
#define FMC_SCRADDR_MDF_SCR_AREA_END_SHIFT (16)
#define FMC_SCRADDR_MDF_SCR_AREA_END_MASK \
          (0x7ff << FMC_SCRADDR_MDF_SCR_AREA_END_SHIFT)
#define FMC_SCRADDR_MDF_SCR_EREN        (1 << 31)

/* WP_EFT register */

#define FMC_WP_EFT_WP_SHIFT             (0)
#define FMC_WP_EFT_WP_MASK              (0x3fffffff << FMC_WP_EFT_WP_SHIFT)

/* WP_MDF register */

#define FMC_WP_MDF_WP_SHIFT             (0)
#define FMC_WP_MDF_WP_MASK              (0x3fffffff << FMC_WP_MDF_WP_SHIFT)

/* BTADDR_EFT register */

#define FMC_BTADDR_EFT_BOOT_ADDR0_SHIFT (0)
#define FMC_BTADDR_EFT_BOOT_ADDR0_MASK \
          (0xffff << FMC_BTADDR_EFT_BOOT_ADDR0_SHIFT)
#define FMC_BTADDR_EFT_BOOT_ADDR1_SHIFT (16)
#define FMC_BTADDR_EFT_BOOT_ADDR1_MASK \
          (0xffff << FMC_BTADDR_EFT_BOOT_ADDR1_SHIFT)

/* BTADDR_MDF register */

#define FMC_BTADDR_MDF_BOOT_ADDR0_SHIFT (0)
#define FMC_BTADDR_MDF_BOOT_ADDR0_MASK \
          (0xffff << FMC_BTADDR_MDF_BOOT_ADDR0_SHIFT)
#define FMC_BTADDR_MDF_BOOT_ADDR1_SHIFT (16)
#define FMC_BTADDR_MDF_BOOT_ADDR1_MASK \
          (0xffff << FMC_BTADDR_MDF_BOOT_ADDR1_SHIFT)

/* OBSTAT1_EFT register */

#define FMC_OBSTAT1_EFT_ITCM_SZ_SHRRAM_SHIFT (0)
#define FMC_OBSTAT1_EFT_ITCM_SZ_SHRRAM_MASK \
          (0xf << FMC_OBSTAT1_EFT_ITCM_SZ_SHRRAM_SHIFT)
#define FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_SHIFT (4)
#define FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_MASK \
          (0xf << FMC_OBSTAT1_EFT_DTCM_SZ_SHRRAM_SHIFT)
#define FMC_OBSTAT1_EFT_DATA_SHIFT      (16)
#define FMC_OBSTAT1_EFT_DATA_MASK       (0xffff << FMC_OBSTAT1_EFT_DATA_SHIFT)

/* OBSTAT1_MDF register */

#define FMC_OBSTAT1_MDF_ITCM_SZ_SHRRAM_SHIFT (0)
#define FMC_OBSTAT1_MDF_ITCM_SZ_SHRRAM_MASK \
          (0xf << FMC_OBSTAT1_MDF_ITCM_SZ_SHRRAM_SHIFT)
#define FMC_OBSTAT1_MDF_DTCM_SZ_SHRRAM_SHIFT (4)
#define FMC_OBSTAT1_MDF_DTCM_SZ_SHRRAM_MASK \
          (0xf << FMC_OBSTAT1_MDF_DTCM_SZ_SHRRAM_SHIFT)
#define FMC_OBSTAT1_MDF_DATA_SHIFT      (16)
#define FMC_OBSTAT1_MDF_DATA_MASK       (0xffff << FMC_OBSTAT1_MDF_DATA_SHIFT)

/* NODEC register */

#define FMC_NODEC_NODEC_AREA_START_SHIFT (0)
#define FMC_NODEC_NODEC_AREA_START_MASK \
          (0x7ff << FMC_NODEC_NODEC_AREA_START_SHIFT)
#define FMC_NODEC_NODEC_AREA_END_SHIFT  (16)
#define FMC_NODEC_NODEC_AREA_END_MASK \
          (0x7ff << FMC_NODEC_NODEC_AREA_END_SHIFT)

/* ECCADDR register */

#define FMC_ECCADDR_ECCADDR_SHIFT       (0)
#define FMC_ECCADDR_ECCADDR_MASK \
          (0xffffffff << FMC_ECCADDR_ECCADDR_SHIFT)

/* AESIV0_EFT register */

#define FMC_AESIV0_EFT_AESIV_SHIFT      (0)
#define FMC_AESIV0_EFT_AESIV_MASK \
          (0xffffffff << FMC_AESIV0_EFT_AESIV_SHIFT)

/* AESIV1_EFT register */

#define FMC_AESIV1_EFT_AESIV_SHIFT      (0)
#define FMC_AESIV1_EFT_AESIV_MASK \
          (0xffffffff << FMC_AESIV1_EFT_AESIV_SHIFT)

/* AESIV2_EFT register */

#define FMC_AESIV2_EFT_AESIV_SHIFT      (0)
#define FMC_AESIV2_EFT_AESIV_MASK \
          (0xffffffff << FMC_AESIV2_EFT_AESIV_SHIFT)

/* AESIV0_MDF register */

#define FMC_AESIV0_MDF_AESIV_SHIFT      (0)
#define FMC_AESIV0_MDF_AESIV_MASK \
          (0xffffffff << FMC_AESIV0_MDF_AESIV_SHIFT)

/* AESIV1_MDF register */

#define FMC_AESIV1_MDF_AESIV_SHIFT      (0)
#define FMC_AESIV1_MDF_AESIV_MASK \
          (0xffffffff << FMC_AESIV1_MDF_AESIV_SHIFT)

/* AESIV2_MDF register */

#define FMC_AESIV2_MDF_AESIV_SHIFT      (0)
#define FMC_AESIV2_MDF_AESIV_MASK \
          (0xffffffff << FMC_AESIV2_MDF_AESIV_SHIFT)

/* PID0 register */

#define FMC_PID0_PID_SHIFT              (0)         /* Product ID 0 */
#define FMC_PID0_PID_MASK               (0xffffffff << FMC_PID0_PID_SHIFT)

/* PID1 register */

#define FMC_PID1_PID_SHIFT              (0)         /* Product ID 1 */
#define FMC_PID1_PID_MASK               (0xffffffff << FMC_PID1_PID_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H73X_75X_FMC_H */
