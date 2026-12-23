/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h77x_78x_nvmc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_NVMC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_NVMC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* NVMC of the GD32H77x/78x line (gd32h77x_78x_nvmc.h, V0.6.0).  It sits
 * at the address of the FMC of the GD32H73x/75x.
 */

/* Register addresses */

#define GD32H7_NVMC_CNVM_KEY      (GD32H7_FMC_BASE + 0x0004)
#define GD32H7_NVMC_CNVM_CTL      (GD32H7_FMC_BASE + 0x000c)
#define GD32H7_NVMC_CNVM_STAT     (GD32H7_FMC_BASE + 0x0010)
#define GD32H7_NVMC_CNVM_ADDR     (GD32H7_FMC_BASE + 0x0014)
#define GD32H7_NVMC_CNVM_CRCRESULT (GD32H7_FMC_BASE + 0x005c)
#define GD32H7_NVMC_CNVM_REPCS    (GD32H7_FMC_BASE + 0x00c8)
#define GD32H7_NVMC_CNVM_ROBBADDR0 (GD32H7_FMC_BASE + 0x00cc)
#define GD32H7_NVMC_CNVM_ROBBADDR1 (GD32H7_FMC_BASE + 0x00d0)
#define GD32H7_NVMC_CNVM_ROBBADDR2 (GD32H7_FMC_BASE + 0x00d4)
#define GD32H7_NVMC_CNVM_ROBBADDR3 (GD32H7_FMC_BASE + 0x00d8)
#define GD32H7_NVMC_CNVM_AUTOERR2ADDR0 (GD32H7_FMC_BASE + 0x00ec)
#define GD32H7_NVMC_CNVM_AUTOERR2ADDR1 (GD32H7_FMC_BASE + 0x00f0)
#define GD32H7_NVMC_CNVM_AUTOERR2ADDR2 (GD32H7_FMC_BASE + 0x00f4)
#define GD32H7_NVMC_CNVM_AUTOERR2ADDR3 (GD32H7_FMC_BASE + 0x00f8)
#define GD32H7_NVMC_CNVM_OTAFAILADDR (GD32H7_FMC_BASE + 0x0128)
#define GD32H7_NVMC_CNVM_PFINJ_KEY (GD32H7_FMC_BASE + 0x01f0)
#define GD32H7_NVMC_CNVM_PFINJ    (GD32H7_FMC_BASE + 0x01f4)
#define GD32H7_NVMC_ECNVM_KEY     (GD32H7_FMC_BASE + 0x0150)
#define GD32H7_NVMC_ECNVM_CTL     (GD32H7_FMC_BASE + 0x0154)
#define GD32H7_NVMC_ECNVM_STAT    (GD32H7_FMC_BASE + 0x0158)
#define GD32H7_NVMC_ECNVM_ADDR    (GD32H7_FMC_BASE + 0x015c)
#define GD32H7_NVMC_ECNVM_ECCADDR (GD32H7_FMC_BASE + 0x0160)
#define GD32H7_NVMC_PERFCTL       (GD32H7_FMC_BASE + 0x0000)
#define GD32H7_NVMC_OBKEY         (GD32H7_FMC_BASE + 0x0008)
#define GD32H7_NVMC_OBCTL         (GD32H7_FMC_BASE + 0x0018)
#define GD32H7_NVMC_OBSTAT0_EFT   (GD32H7_FMC_BASE + 0x001c)
#define GD32H7_NVMC_OBSTAT0_MDF   (GD32H7_FMC_BASE + 0x0020)
#define GD32H7_NVMC_DCRPADDR_EFT  (GD32H7_FMC_BASE + 0x0028)
#define GD32H7_NVMC_DCRPADDR_MDF  (GD32H7_FMC_BASE + 0x002c)
#define GD32H7_NVMC_SCRADDR_EFT   (GD32H7_FMC_BASE + 0x0030)
#define GD32H7_NVMC_SCRADDR_MDF   (GD32H7_FMC_BASE + 0x0034)
#define GD32H7_NVMC_WP_CNVM_EFT   (GD32H7_FMC_BASE + 0x0038)
#define GD32H7_NVMC_WP_CNVM_MDF   (GD32H7_FMC_BASE + 0x003c)
#define GD32H7_NVMC_BTADDR_EFT    (GD32H7_FMC_BASE + 0x0040)
#define GD32H7_NVMC_BTADDR_MDF    (GD32H7_FMC_BASE + 0x0044)
#define GD32H7_NVMC_OBSTAT1_EFT   (GD32H7_FMC_BASE + 0x0050)
#define GD32H7_NVMC_OBSTAT1_MDF   (GD32H7_FMC_BASE + 0x0054)
#define GD32H7_NVMC_WP0_ECNVM_EFT (GD32H7_FMC_BASE + 0x0080)
#define GD32H7_NVMC_WP1_ECNVM_EFT (GD32H7_FMC_BASE + 0x0084)
#define GD32H7_NVMC_WP0_ECNVM_MDF (GD32H7_FMC_BASE + 0x0088)
#define GD32H7_NVMC_WP1_ECNVM_MDF (GD32H7_FMC_BASE + 0x008c)
#define GD32H7_NVMC_OBREPCTL_EFT  (GD32H7_FMC_BASE + 0x0090)
#define GD32H7_NVMC_OBREPCTL_MDF  (GD32H7_FMC_BASE + 0x0094)
#define GD32H7_NVMC_OBREPSTADDR_EFT (GD32H7_FMC_BASE + 0x0098)
#define GD32H7_NVMC_OBREPENDADDR_EFT (GD32H7_FMC_BASE + 0x009c)
#define GD32H7_NVMC_OBREPSTADDR_MDF (GD32H7_FMC_BASE + 0x00a0)
#define GD32H7_NVMC_OBREPENDADDR_MDF (GD32H7_FMC_BASE + 0x00a4)
#define GD32H7_NVMC_BLANKADDR     (GD32H7_FMC_BASE + 0x00fc)
#define GD32H7_NVMC_PID0          (GD32H7_FMC_BASE + 0x0100)
#define GD32H7_NVMC_PID1          (GD32H7_FMC_BASE + 0x0104)
#define GD32H7_NVMC_CS            (GD32H7_FMC_BASE + 0x0330)
#define GD32H7_NVMC_OTP_CTL       (GD32H7_FMC_BASE + 0x0200)
#define GD32H7_NVMC_OTP_STAT      (GD32H7_FMC_BASE + 0x0204)
#define GD32H7_NVMC_OTP_USER_CTL0 (GD32H7_FMC_BASE + 0x020c)
#define GD32H7_NVMC_OTP_USER_CTL1 (GD32H7_FMC_BASE + 0x0210)
#define GD32H7_NVMC_OTP_USER_CTL2 (GD32H7_FMC_BASE + 0x0214)
#define GD32H7_NVMC_OTP_USER_CTL3 (GD32H7_FMC_BASE + 0x0218)
#define GD32H7_NVMC_OTP_USER_CTL4 (GD32H7_FMC_BASE + 0x021c)
#define GD32H7_NVMC_OTP_USER_CTL5 (GD32H7_FMC_BASE + 0x0220)

/* CNVM_KEY register */

#define NVMC_CNVM_KEY_KEY_SHIFT         (0)
#define NVMC_CNVM_KEY_KEY_MASK \
          (0xffffffff << NVMC_CNVM_KEY_KEY_SHIFT)

/* Keys that unlock CNVM_CTL and ECNVM_CTL, written in this order */

#define NVMC_UNLOCK_KEY0                (0x45670123)
#define NVMC_UNLOCK_KEY1                (0xcdef89ab)

/* CNVM_CTL register */

#define NVMC_CNVM_CTL_REPRESC           (1 << 31)
#define NVMC_CNVM_CTL_CRCRERRIE         (1 << 28)
#define NVMC_CNVM_CTL_CRCENDCALIE       (1 << 27)
#define NVMC_CNVM_CTL_AUTOECCDERRDETIE  (1 << 26)
#define NVMC_CNVM_CTL_RSERRIE           (1 << 24)
#define NVMC_CNVM_CTL_RPERRIE           (1 << 23)
#define NVMC_CNVM_CTL_OTAFAILCNT_SHIFT  (19)        /* OTA fail times count */
#define NVMC_CNVM_CTL_OTAFAILCNT_MASK \
          (0x3 << NVMC_CNVM_CTL_OTAFAILCNT_SHIFT)
#define NVMC_CNVM_CTL_PGSERRIE          (1 << 18)
#define NVMC_CNVM_CTL_WPERRIE           (1 << 17)
#define NVMC_CNVM_CTL_ENDIE             (1 << 16)
#define NVMC_CNVM_CTL_CRCSTART          (1 << 15)
#define NVMC_CNVM_CTL_CNVM_ECC_LK       (1 << 10)
#define NVMC_CNVM_CTL_CNVM_ECC_MODE_SHIFT (8)
#define NVMC_CNVM_CTL_CNVM_ECC_MODE_MASK \
          (0x3 << NVMC_CNVM_CTL_CNVM_ECC_MODE_SHIFT)
#define NVMC_CNVM_CTL_START             (1 << 7)
#define NVMC_CNVM_CTL_CER               (1 << 4)
#define NVMC_CNVM_CTL_MER               (1 << 3)
#define NVMC_CNVM_CTL_SER               (1 << 2)
#define NVMC_CNVM_CTL_PG                (1 << 1)
#define NVMC_CNVM_CTL_LK                (1 << 0)

/* CNVM_STAT register */

#define NVMC_CNVM_STAT_CNVMECCF         (1 << 31)
#define NVMC_CNVM_STAT_BOOT_AT_CHECK_SYS_EFT (1 << 30)
#define NVMC_CNVM_STAT_BOOT_AT_CHECK_SYS_MDF (1 << 29)
#define NVMC_CNVM_STAT_CRCRERR          (1 << 28)
#define NVMC_CNVM_STAT_CRCENDCAL        (1 << 27)
#define NVMC_CNVM_STAT_AUTOECCDERRDET   (1 << 26)
#define NVMC_CNVM_STAT_RSERR            (1 << 24)
#define NVMC_CNVM_STAT_RPERR            (1 << 23)
#define NVMC_CNVM_STAT_UPDATESTRERR     (1 << 22)
#define NVMC_CNVM_STAT_ECNVM_ENDF       (1 << 21)
#define NVMC_CNVM_STAT_OTASUC           (1 << 20)
#define NVMC_CNVM_STAT_OTAFAIL          (1 << 19)
#define NVMC_CNVM_STAT_PGSERR           (1 << 18)
#define NVMC_CNVM_STAT_WPERR            (1 << 17)
#define NVMC_CNVM_STAT_ENDF             (1 << 16)
#define NVMC_CNVM_STAT_NVMVER_SHIFT     (14)        /* NVM version bits */
#define NVMC_CNVM_STAT_NVMVER_MASK      (0x3 << NVMC_CNVM_STAT_NVMVER_SHIFT)
#define NVMC_CNVM_STAT_CRCBUSY          (1 << 3)
#define NVMC_CNVM_STAT_BUSY             (1 << 0)    /* The CNVM is busy bit */

/* CNVM_ADDR register */

#define NVMC_CNVM_ADDR_ADDR_SHIFT       (0)
#define NVMC_CNVM_ADDR_ADDR_MASK \
          (0xffffffff << NVMC_CNVM_ADDR_ADDR_SHIFT)

/* CNVM_CRCRESULT register */

#define NVMC_CNVM_CRCRESULT_CRC_RESULT_SHIFT (0)    /* CNVM CRC result bits */
#define NVMC_CNVM_CRCRESULT_CRC_RESULT_MASK \
          (0xffffffff << NVMC_CNVM_CRCRESULT_CRC_RESULT_SHIFT)

/* CNVM_REPCS register */

#define NVMC_CNVM_REPCS_BLANKMODE       (1 << 20)
#define NVMC_CNVM_REPCS_ROBBCNT_SHIFT   (16)
#define NVMC_CNVM_REPCS_ROBBCNT_MASK    (0xf << NVMC_CNVM_REPCS_ROBBCNT_SHIFT)
#define NVMC_CNVM_REPCS_REPERRSTAT_SHIFT (8)
#define NVMC_CNVM_REPCS_REPERRSTAT_MASK \
          (0xf << NVMC_CNVM_REPCS_REPERRSTAT_SHIFT)
#define NVMC_CNVM_REPCS_ECNVM_BLANKIE   (1 << 6)
#define NVMC_CNVM_REPCS_ECNVM_BLANK     (1 << 5)
#define NVMC_CNVM_REPCS_REPDONEIE       (1 << 3)
#define NVMC_CNVM_REPCS_REPEND          (1 << 2)    /* Self-repair end flag */
#define NVMC_CNVM_REPCS_REPSTRERR       (1 << 1)
#define NVMC_CNVM_REPCS_REPSTART        (1 << 0)    /* Repair start bit */

/* CNVM_ROBBADDRX register */

#define NVMC_CNVM_ROBBADDRX_ROBBADDR_SHIFT (5)
#define NVMC_CNVM_ROBBADDRX_ROBBADDR_MASK \
          (0xffff << NVMC_CNVM_ROBBADDRX_ROBBADDR_SHIFT)
#define NVMC_CNVM_ROBBADDRX_ROBBADDRSTAT_SHIFT (0)  /* State of ROBBADDR */
#define NVMC_CNVM_ROBBADDRX_ROBBADDRSTAT_MASK \
          (0x3 << NVMC_CNVM_ROBBADDRX_ROBBADDRSTAT_SHIFT)

/* CNVM_AUTOERR2ADDRX register */

#define NVMC_CNVM_AUTOERR2ADDRX_AUTOERR2ADDR_SHIFT (5)
#define NVMC_CNVM_AUTOERR2ADDRX_AUTOERR2ADDR_MASK \
          (0x7ffffff << NVMC_CNVM_AUTOERR2ADDRX_AUTOERR2ADDR_SHIFT)
#define NVMC_CNVM_AUTOERR2ADDRX_AUTOERR2ADDRSTAT (1 << 0)

/* CNVM_OTAFAILADDR register */

#define NVMC_CNVM_OTAFAILADDR_OTAFAILADDR_SHIFT (0)
#define NVMC_CNVM_OTAFAILADDR_OTAFAILADDR_MASK \
          (0x1fffff << NVMC_CNVM_OTAFAILADDR_OTAFAILADDR_SHIFT)

/* CNVM_PFINJ_KEY register */

#define NVMC_CNVM_PFINJ_KEY_PFINJ_KEY_SHIFT (0)
#define NVMC_CNVM_PFINJ_KEY_PFINJ_KEY_MASK \
          (0xffffffff << NVMC_CNVM_PFINJ_KEY_PFINJ_KEY_SHIFT)

/* CNVM_PFINJ register */

#define NVMC_CNVM_PFINJ_CNVM0_PFINJ_DATA_SHIFT (4)
#define NVMC_CNVM_PFINJ_CNVM0_PFINJ_DATA_MASK \
          (0x7 << NVMC_CNVM_PFINJ_CNVM0_PFINJ_DATA_SHIFT)
#define NVMC_CNVM_PFINJ_CNVM1_PFINJ_DATA_SHIFT (7)
#define NVMC_CNVM_PFINJ_CNVM1_PFINJ_DATA_MASK \
          (0x7 << NVMC_CNVM_PFINJ_CNVM1_PFINJ_DATA_SHIFT)
#define NVMC_CNVM_PFINJ_PFINJEN_SHIFT   (12)
#define NVMC_CNVM_PFINJ_PFINJEN_MASK    (0x3 << NVMC_CNVM_PFINJ_PFINJEN_SHIFT)

/* ECNVM_KEY register */

#define NVMC_ECNVM_KEY_KEY_SHIFT        (0)
#define NVMC_ECNVM_KEY_KEY_MASK \
          (0xffffffff << NVMC_ECNVM_KEY_KEY_SHIFT)

/* ECNVM_CTL register */

#define NVMC_ECNVM_CTL_LK               (1 << 0)
#define NVMC_ECNVM_CTL_PG               (1 << 1)
#define NVMC_ECNVM_CTL_SER              (1 << 2)
#define NVMC_ECNVM_CTL_MER              (1 << 3)
#define NVMC_ECNVM_CTL_PGCHEN           (1 << 4)
#define NVMC_ECNVM_CTL_PER              (1 << 6)
#define NVMC_ECNVM_CTL_START            (1 << 7)
#define NVMC_ECNVM_CTL_ENDIE            (1 << 16)
#define NVMC_ECNVM_CTL_WPERRIE          (1 << 17)
#define NVMC_ECNVM_CTL_PGSERRIE         (1 << 18)
#define NVMC_ECNVM_CTL_RPERRIE          (1 << 23)
#define NVMC_ECNVM_CTL_RSERRIE          (1 << 24)
#define NVMC_ECNVM_CTL_ECCDETIE         (1 << 26)
#define NVMC_ECNVM_CTL_CHIP_REMOVE_EN   (1 << 31)

/* ECNVM_STAT register */

#define NVMC_ECNVM_STAT_BUSY            (1 << 0)    /* Ecnvm busy flag bit */
#define NVMC_ECNVM_STAT_ENDF            (1 << 16)
#define NVMC_ECNVM_STAT_WPERR           (1 << 17)
#define NVMC_ECNVM_STAT_PGSERR          (1 << 18)
#define NVMC_ECNVM_STAT_RPERR           (1 << 23)
#define NVMC_ECNVM_STAT_RSERR           (1 << 24)
#define NVMC_ECNVM_STAT_ECCDET          (1 << 26)
#define NVMC_ECNVM_STAT_ECNVM_ECCF      (1 << 31)

/* ECNVM_ADDR register */

#define NVMC_ECNVM_ADDR_ADDR_SHIFT      (0)
#define NVMC_ECNVM_ADDR_ADDR_MASK \
          (0xffffffff << NVMC_ECNVM_ADDR_ADDR_SHIFT)

/* ECNVM_ECCADDR register */

#define NVMC_ECNVM_ECCADDR_ECCADDR_SHIFT (0)
#define NVMC_ECNVM_ECCADDR_ECCADDR_MASK \
          (0xffffffff << NVMC_ECNVM_ECCADDR_ECCADDR_SHIFT)

/* PERFCTL register */

#define NVMC_PERFCTL_EMPTY_CNVM_BUF     (1 << 31)
#define NVMC_PERFCTL_CNVM_BUF_MODE      (1 << 24)   /* CNVM buffer mode */
#define NVMC_PERFCTL_ECNVM_BUF_PFETCH_SHIFT (22)
#define NVMC_PERFCTL_ECNVM_BUF_PFETCH_MASK \
          (0x3 << NVMC_PERFCTL_ECNVM_BUF_PFETCH_SHIFT)
#define NVMC_PERFCTL_ECNVM_PG_SZ_SHIFT  (20)        /* Ecnvm program size */
#define NVMC_PERFCTL_ECNVM_PG_SZ_MASK \
          (0x3 << NVMC_PERFCTL_ECNVM_PG_SZ_SHIFT)
#define NVMC_PERFCTL_CNVM_GP_BUFSZ_SHIFT (18)
#define NVMC_PERFCTL_CNVM_GP_BUFSZ_MASK \
          (0x3 << NVMC_PERFCTL_CNVM_GP_BUFSZ_SHIFT)
#define NVMC_PERFCTL_CNVM_CPU_BUFSZ_SHIFT (16)
#define NVMC_PERFCTL_CNVM_CPU_BUFSZ_MASK \
          (0x3 << NVMC_PERFCTL_CNVM_CPU_BUFSZ_SHIFT)
#define NVMC_PERFCTL_DTREN              (1 << 15)
#define NVMC_PERFCTL_WSCNT_SHIFT        (0)
#define NVMC_PERFCTL_WSCNT_MASK         (0xf << NVMC_PERFCTL_WSCNT_SHIFT)

/* OBKEY register */

#define NVMC_OBKEY_OBKEY_SHIFT          (0)
#define NVMC_OBKEY_OBKEY_MASK           (0xffffffff << NVMC_OBKEY_OBKEY_SHIFT)

/* OBCTL register */

#define NVMC_OBCTL_OBLK                 (1 << 0)    /* NVMC_OBCTL lock bit */
#define NVMC_OBCTL_OBSTART              (1 << 1)
#define NVMC_OBCTL_OBMERRIE             (1 << 30)
#define NVMC_OBCTL_OBMERR               (1 << 31)

/* OBSTAT0_EFT register */

#define NVMC_OBSTAT0_EFT_DISLFI         (1 << 0)
#define NVMC_OBSTAT0_EFT_NOPRINT        (1 << 1)
#define NVMC_OBSTAT0_EFT_BOR_TH_SHIFT   (2)
#define NVMC_OBSTAT0_EFT_BOR_TH_MASK    (0x3 << NVMC_OBSTAT0_EFT_BOR_TH_SHIFT)
#define NVMC_OBSTAT0_EFT_NWDG_HW        (1 << 4)
#define NVMC_OBSTAT0_EFT_VFALL          (1 << 5)
#define NVMC_OBSTAT0_EFT_NRST_DPSLP     (1 << 6)
#define NVMC_OBSTAT0_EFT_NRST_STDBY     (1 << 7)
#define NVMC_OBSTAT0_EFT_SPC_SHIFT      (8)
#define NVMC_OBSTAT0_EFT_SPC_MASK       (0xff << NVMC_OBSTAT0_EFT_SPC_SHIFT)
#define NVMC_OBSTAT0_EFT_OTA_CHECK      (1 << 16)
#define NVMC_OBSTAT0_EFT_FWDGSPD_DPSLP  (1 << 17)
#define NVMC_OBSTAT0_EFT_FWDGSPD_STDBY  (1 << 18)
#define NVMC_OBSTAT0_EFT_FW_UPDATE      (1 << 19)
#define NVMC_OBSTAT0_EFT_SWAP           (1 << 20)
#define NVMC_OBSTAT0_EFT_SCR            (1 << 21)
#define NVMC_OBSTAT0_EFT_ITCMECCEN      (1 << 22)
#define NVMC_OBSTAT0_EFT_DTCM0ECCEN     (1 << 23)
#define NVMC_OBSTAT0_EFT_DTCM1ECCEN     (1 << 24)
#define NVMC_OBSTAT0_EFT_R2_SRAM_ECCEN  (1 << 25)
#define NVMC_OBSTAT0_EFT_R1_SRAM_ECCEN  (1 << 26)
#define NVMC_OBSTAT0_EFT_R0_SRAM_ECCEN  (1 << 27)
#define NVMC_OBSTAT0_EFT_CNVM_ECC_OVRD  (1 << 28)
#define NVMC_OBSTAT0_EFT_IOSPDOPEN      (1 << 29)
#define NVMC_OBSTAT0_EFT_NOPIPE_MODE    (1 << 30)
#define NVMC_OBSTAT0_EFT_VFIMG          (1 << 31)

/* OBSTAT0_MDF register */

#define NVMC_OBSTAT0_MDF_DISLFI         (1 << 0)
#define NVMC_OBSTAT0_MDF_NOPRINT        (1 << 1)
#define NVMC_OBSTAT0_MDF_BOR_TH_SHIFT   (2)
#define NVMC_OBSTAT0_MDF_BOR_TH_MASK    (0x3 << NVMC_OBSTAT0_MDF_BOR_TH_SHIFT)
#define NVMC_OBSTAT0_MDF_NWDG_HW        (1 << 4)
#define NVMC_OBSTAT0_MDF_VFALL          (1 << 5)
#define NVMC_OBSTAT0_MDF_NRST_DPSLP     (1 << 6)
#define NVMC_OBSTAT0_MDF_NRST_STDBY     (1 << 7)
#define NVMC_OBSTAT0_MDF_SPC_SHIFT      (8)
#define NVMC_OBSTAT0_MDF_SPC_MASK       (0xff << NVMC_OBSTAT0_MDF_SPC_SHIFT)
#define NVMC_OBSTAT0_MDF_OTA_CHECK      (1 << 16)
#define NVMC_OBSTAT0_MDF_FWDGSPD_DPSLP  (1 << 17)
#define NVMC_OBSTAT0_MDF_FWDGSPD_STDBY  (1 << 18)
#define NVMC_OBSTAT0_MDF_FW_UPDATE      (1 << 19)
#define NVMC_OBSTAT0_MDF_SWAP           (1 << 20)
#define NVMC_OBSTAT0_MDF_SCR            (1 << 21)
#define NVMC_OBSTAT0_MDF_ITCMECCEN      (1 << 22)
#define NVMC_OBSTAT0_MDF_DTCM0ECCEN     (1 << 23)
#define NVMC_OBSTAT0_MDF_DTCM1ECCEN     (1 << 24)
#define NVMC_OBSTAT0_MDF_R2_SRAM_ECCEN  (1 << 25)
#define NVMC_OBSTAT0_MDF_R1_SRAM_ECCEN  (1 << 26)
#define NVMC_OBSTAT0_MDF_R0_SRAM_ECCEN  (1 << 27)
#define NVMC_OBSTAT0_MDF_CNVM_ECC_OVRD  (1 << 28)
#define NVMC_OBSTAT0_MDF_IOSPDOPEN      (1 << 29)
#define NVMC_OBSTAT0_MDF_NOPIPE_MODE    (1 << 30)
#define NVMC_OBSTAT0_MDF_VFIMG          (1 << 31)

/* DCRPADDR_EFT register */

#define NVMC_DCRPADDR_EFT_DCRP_AREA_START_SHIFT (0)
#define NVMC_DCRPADDR_EFT_DCRP_AREA_START_MASK \
          (0x1ff << NVMC_DCRPADDR_EFT_DCRP_AREA_START_SHIFT)
#define NVMC_DCRPADDR_EFT_ECNVM_BANK1_DCRP_EN (1 << 13)
#define NVMC_DCRPADDR_EFT_ECNVM_BANK0_DCRP_EN (1 << 14)
#define NVMC_DCRPADDR_EFT_CNVM_DCRP_EN  (1 << 15)
#define NVMC_DCRPADDR_EFT_DCRP_AREA_END_SHIFT (16)
#define NVMC_DCRPADDR_EFT_DCRP_AREA_END_MASK \
          (0x1ff << NVMC_DCRPADDR_EFT_DCRP_AREA_END_SHIFT)
#define NVMC_DCRPADDR_EFT_ECNVM_BANK1_DCRP_EREN (1 << 29)
#define NVMC_DCRPADDR_EFT_ECNVM_BANK0_DCRP_EREN (1 << 30)
#define NVMC_DCRPADDR_EFT_CNVM_DCRP_EREN (1 << 31)

/* DCRPADDR_MDF register */

#define NVMC_DCRPADDR_MDF_DCRP_AREA_START_SHIFT (0)
#define NVMC_DCRPADDR_MDF_DCRP_AREA_START_MASK \
          (0x1ff << NVMC_DCRPADDR_MDF_DCRP_AREA_START_SHIFT)
#define NVMC_DCRPADDR_MDF_ECNVM_BANK1_DCRP_EN (1 << 13)
#define NVMC_DCRPADDR_MDF_ECNVM_BANK0_DCRP_EN (1 << 14)
#define NVMC_DCRPADDR_MDF_CNVM_DCRP_EN  (1 << 15)
#define NVMC_DCRPADDR_MDF_DCRP_AREA_END_SHIFT (16)
#define NVMC_DCRPADDR_MDF_DCRP_AREA_END_MASK \
          (0x1ff << NVMC_DCRPADDR_MDF_DCRP_AREA_END_SHIFT)
#define NVMC_DCRPADDR_MDF_ECNVM_BANK1_DCRP_EREN (1 << 29)
#define NVMC_DCRPADDR_MDF_ECNVM_BANK0_DCRP_EREN (1 << 30)
#define NVMC_DCRPADDR_MDF_CNVM_DCRP_EREN (1 << 31)

/* SCRADDR_EFT register */

#define NVMC_SCRADDR_EFT_SCR_AREA_START_SHIFT (0)
#define NVMC_SCRADDR_EFT_SCR_AREA_START_MASK \
          (0x1ff << NVMC_SCRADDR_EFT_SCR_AREA_START_SHIFT)
#define NVMC_SCRADDR_EFT_ECNVM_BANK1_SCR_EN (1 << 13)
#define NVMC_SCRADDR_EFT_ECNVM_BANK0_SCR_EN (1 << 14)
#define NVMC_SCRADDR_EFT_CNVM_SCR_EN    (1 << 15)
#define NVMC_SCRADDR_EFT_SCR_AREA_END_SHIFT (16)
#define NVMC_SCRADDR_EFT_SCR_AREA_END_MASK \
          (0x1ff << NVMC_SCRADDR_EFT_SCR_AREA_END_SHIFT)
#define NVMC_SCRADDR_EFT_ECNVM_BANK1_SCR_EREN (1 << 29)
#define NVMC_SCRADDR_EFT_ECNVM_BANK0_SCR_EREN (1 << 30)
#define NVMC_SCRADDR_EFT_CNVM_SCR_EREN  (1 << 31)

/* SCRADDR_MDF register */

#define NVMC_SCRADDR_MDF_SCR_AREA_START_SHIFT (0)
#define NVMC_SCRADDR_MDF_SCR_AREA_START_MASK \
          (0x1ff << NVMC_SCRADDR_MDF_SCR_AREA_START_SHIFT)
#define NVMC_SCRADDR_MDF_ECNVM_BANK1_SCR_EN (1 << 13)
#define NVMC_SCRADDR_MDF_ECNVM_BANK0_SCR_EN (1 << 14)
#define NVMC_SCRADDR_MDF_CNVM_SCR_EN    (1 << 15)
#define NVMC_SCRADDR_MDF_SCR_AREA_END_SHIFT (16)
#define NVMC_SCRADDR_MDF_SCR_AREA_END_MASK \
          (0x1ff << NVMC_SCRADDR_MDF_SCR_AREA_END_SHIFT)
#define NVMC_SCRADDR_MDF_ECNVM_BANK1_SCR_EREN (1 << 29)
#define NVMC_SCRADDR_MDF_ECNVM_BANK0_SCR_EREN (1 << 30)
#define NVMC_SCRADDR_MDF_CNVM_SCR_EREN  (1 << 31)

/* BTADDR_EFT register */

#define NVMC_BTADDR_EFT_BOOT_ADDR0_SHIFT (0)
#define NVMC_BTADDR_EFT_BOOT_ADDR0_MASK \
          (0xffff << NVMC_BTADDR_EFT_BOOT_ADDR0_SHIFT)
#define NVMC_BTADDR_EFT_BOOT_ADDR1_SHIFT (16)
#define NVMC_BTADDR_EFT_BOOT_ADDR1_MASK \
          (0xffff << NVMC_BTADDR_EFT_BOOT_ADDR1_SHIFT)

/* BTADDR_MDF register */

#define NVMC_BTADDR_MDF_BOOT_ADDR0_SHIFT (0)
#define NVMC_BTADDR_MDF_BOOT_ADDR0_MASK \
          (0xffff << NVMC_BTADDR_MDF_BOOT_ADDR0_SHIFT)
#define NVMC_BTADDR_MDF_BOOT_ADDR1_SHIFT (16)
#define NVMC_BTADDR_MDF_BOOT_ADDR1_MASK \
          (0xffff << NVMC_BTADDR_MDF_BOOT_ADDR1_SHIFT)

/* OBSTAT1_EFT register */

#define NVMC_OBSTAT1_EFT_ITCM_AXI_SHARED_SHIFT (0)
#define NVMC_OBSTAT1_EFT_ITCM_AXI_SHARED_MASK \
          (0x7 << NVMC_OBSTAT1_EFT_ITCM_AXI_SHARED_SHIFT)
#define NVMC_OBSTAT1_EFT_ITCM_DTCM_SHARED_SHIFT (4)
#define NVMC_OBSTAT1_EFT_ITCM_DTCM_SHARED_MASK \
          (0x7 << NVMC_OBSTAT1_EFT_ITCM_DTCM_SHARED_SHIFT)
#define NVMC_OBSTAT1_EFT_DATA_SHIFT     (16)
#define NVMC_OBSTAT1_EFT_DATA_MASK \
          (0x7fff << NVMC_OBSTAT1_EFT_DATA_SHIFT)
#define NVMC_OBSTAT1_EFT_CPUBUSTO       (1 << 31)

/* OBSTAT1_MDF register */

#define NVMC_OBSTAT1_MDF_ITCM_AXI_SHARED_SHIFT (0)
#define NVMC_OBSTAT1_MDF_ITCM_AXI_SHARED_MASK \
          (0x7 << NVMC_OBSTAT1_MDF_ITCM_AXI_SHARED_SHIFT)
#define NVMC_OBSTAT1_MDF_ITCM_DTCM_SHARED_SHIFT (4)
#define NVMC_OBSTAT1_MDF_ITCM_DTCM_SHARED_MASK \
          (0x7 << NVMC_OBSTAT1_MDF_ITCM_DTCM_SHARED_SHIFT)
#define NVMC_OBSTAT1_MDF_DATA_SHIFT     (16)
#define NVMC_OBSTAT1_MDF_DATA_MASK \
          (0x7fff << NVMC_OBSTAT1_MDF_DATA_SHIFT)
#define NVMC_OBSTAT1_MDF_CPUBUSTO       (1 << 31)

/* Erase and program protection.  The number of bits depends on the flash:
 * 1664 KB of CNVM (I), 2048 KB of CNVM with 3584 KB (P) or 7680 KB (W) of
 * ECNVM.
 */

/* WP_CNVM_EFT and WP_CNVM_MDF registers */

#define NVMC_WP_CNVM_EFT_WP_SHIFT       (0)
#define NVMC_WP_CNVM_MDF_WP_SHIFT       (0)

#ifdef CONFIG_GD32H7_FLASH_CONFIG_I
#  define NVMC_WP_CNVM_EFT_WP_MASK      (0x1fff << NVMC_WP_CNVM_EFT_WP_SHIFT)
#  define NVMC_WP_CNVM_MDF_WP_MASK      (0x1fff << NVMC_WP_CNVM_MDF_WP_SHIFT)
#else
#  define NVMC_WP_CNVM_EFT_WP_MASK      (0xffff << NVMC_WP_CNVM_EFT_WP_SHIFT)
#  define NVMC_WP_CNVM_MDF_WP_MASK      (0xffff << NVMC_WP_CNVM_MDF_WP_SHIFT)
#endif

/* WP0_ECNVM_EFT and WP0_ECNVM_MDF registers */

#ifndef CONFIG_GD32H7_FLASH_CONFIG_I
#  define NVMC_WP0_ECNVM_EFT_WP_SHIFT   (0)
#  define NVMC_WP0_ECNVM_MDF_WP_SHIFT   (0)
#endif

#if defined(CONFIG_GD32H7_FLASH_CONFIG_P)
#  define NVMC_WP0_ECNVM_EFT_WP_MASK    (0xfffffff << 0)
#  define NVMC_WP0_ECNVM_MDF_WP_MASK    (0xfffffff << 0)
#elif defined(CONFIG_GD32H7_FLASH_CONFIG_W)
#  define NVMC_WP0_ECNVM_EFT_WP_MASK    (0xffffffff << 0)
#  define NVMC_WP0_ECNVM_MDF_WP_MASK    (0xffffffff << 0)
#endif

/* WP1_ECNVM_EFT and WP1_ECNVM_MDF registers */

#ifdef CONFIG_GD32H7_FLASH_CONFIG_W
#  define NVMC_WP1_ECNVM_EFT_WP_SHIFT   (0)
#  define NVMC_WP1_ECNVM_EFT_WP_MASK    (0xfffffff << 0)
#  define NVMC_WP1_ECNVM_MDF_WP_SHIFT   (0)
#  define NVMC_WP1_ECNVM_MDF_WP_MASK    (0xfffffff << 0)
#endif

/* OBREPCTL_EFT register */

#define NVMC_OBREPCTL_EFT_DIEEN         (1 << 0)
#define NVMC_OBREPCTL_EFT_HWREPMOD      (1 << 1)
#define NVMC_OBREPCTL_EFT_REPUNLK_SHIFT (3)
#define NVMC_OBREPCTL_EFT_REPUNLK_MASK \
          (0x3 << NVMC_OBREPCTL_EFT_REPUNLK_SHIFT)
#define NVMC_OBREPCTL_EFT_BBREPLEN      (1 << 5)
#define NVMC_OBREPCTL_EFT_DIESZ_SHIFT   (8)
#define NVMC_OBREPCTL_EFT_DIESZ_MASK \
          (0x1f << NVMC_OBREPCTL_EFT_DIESZ_SHIFT)
#define NVMC_OBREPCTL_EFT_BBMODE        (1 << 13)
#define NVMC_OBREPCTL_EFT_SYSRSTREPDIS  (1 << 14)
#define NVMC_OBREPCTL_EFT_PORRSTREPDIS  (1 << 15)
#define NVMC_OBREPCTL_EFT_UPDATESZ_SHIFT (26)
#define NVMC_OBREPCTL_EFT_UPDATESZ_MASK \
          (0x3f << NVMC_OBREPCTL_EFT_UPDATESZ_SHIFT)

/* OBREPCTL_MDF register */

#define NVMC_OBREPCTL_MDF_DIEEN         (1 << 0)
#define NVMC_OBREPCTL_MDF_HWREPMOD      (1 << 1)
#define NVMC_OBREPCTL_MDF_REPUNLK_SHIFT (3)
#define NVMC_OBREPCTL_MDF_REPUNLK_MASK \
          (0x3 << NVMC_OBREPCTL_MDF_REPUNLK_SHIFT)
#define NVMC_OBREPCTL_MDF_BBREPLEN      (1 << 5)
#define NVMC_OBREPCTL_MDF_DIESZ_SHIFT   (8)
#define NVMC_OBREPCTL_MDF_DIESZ_MASK \
          (0x1f << NVMC_OBREPCTL_MDF_DIESZ_SHIFT)
#define NVMC_OBREPCTL_MDF_BBMODE        (1 << 13)
#define NVMC_OBREPCTL_MDF_SYSRSTREPDIS  (1 << 14)
#define NVMC_OBREPCTL_MDF_PORRSTREPDIS  (1 << 15)
#define NVMC_OBREPCTL_MDF_UPDATESZ_SHIFT (26)
#define NVMC_OBREPCTL_MDF_UPDATESZ_MASK \
          (0x3f << NVMC_OBREPCTL_MDF_UPDATESZ_SHIFT)

/* OBREPSTADDR_EFT register */

#define NVMC_OBREPSTADDR_EFT_STARTADDR_SHIFT (5)
#define NVMC_OBREPSTADDR_EFT_STARTADDR_MASK \
          (0xffff << NVMC_OBREPSTADDR_EFT_STARTADDR_SHIFT)

/* OBREPENDADDR_EFT register */

#define NVMC_OBREPENDADDR_EFT_ENDADDR_SHIFT (5)
#define NVMC_OBREPENDADDR_EFT_ENDADDR_MASK \
          (0xffff << NVMC_OBREPENDADDR_EFT_ENDADDR_SHIFT)

/* OBREPSTADDR_MDF register */

#define NVMC_OBREPSTADDR_MDF_STARTADDR_SHIFT (5)
#define NVMC_OBREPSTADDR_MDF_STARTADDR_MASK \
          (0xffff << NVMC_OBREPSTADDR_MDF_STARTADDR_SHIFT)

/* OBREPENDADDR_EFT register */

#define NVMC_OBREPENDADDR_MDF_ENDADDR_SHIFT (5)
#define NVMC_OBREPENDADDR_MDF_ENDADDR_MASK \
          (0xffff << NVMC_OBREPENDADDR_MDF_ENDADDR_SHIFT)

/* OBBBADDRX_EFT register */

#define NVMC_OBBBADDRX_EFT_OBBBADDRVLD  (1 << 0)
#define NVMC_OBBBADDRX_EFT_OBBBADDR_SHIFT (5)
#define NVMC_OBBBADDRX_EFT_OBBBADDR_MASK \
          (0xffff << NVMC_OBBBADDRX_EFT_OBBBADDR_SHIFT)

/* OBBBADDRX_MDF register */

#define NVMC_OBBBADDRX_MDF_OBBBADDRVLD  (1 << 0)
#define NVMC_OBBBADDRX_MDF_OBBBADDR_SHIFT (5)
#define NVMC_OBBBADDRX_MDF_OBBBADDR_MASK \
          (0xffff << NVMC_OBBBADDRX_MDF_OBBBADDR_SHIFT)

/* BLANKADDR register */

#define NVMC_BLANKADDR_BLANKADDR_SHIFT  (5)
#define NVMC_BLANKADDR_BLANKADDR_MASK \
          (0xffff << NVMC_BLANKADDR_BLANKADDR_SHIFT)

/* PID0 register */

#define NVMC_PID0_PID_SHIFT             (0)         /* Product ID 0 */
#define NVMC_PID0_PID_MASK              (0xffffffff << NVMC_PID0_PID_SHIFT)

/* PID1 register */

#define NVMC_PID1_PID_SHIFT             (0)         /* Product ID 1 */
#define NVMC_PID1_PID_MASK              (0xffffffff << NVMC_PID1_PID_SHIFT)

/* CS register */

#define NVMC_CS_ECBBUSY                 (1 << 31)

/* OTP_CTL register */

#define NVMC_OTP_CTL_AES_KEY_CRC_SHIFT  (24)
#define NVMC_OTP_CTL_AES_KEY_CRC_MASK \
          (0xff << NVMC_OTP_CTL_AES_KEY_CRC_SHIFT)
#define NVMC_OTP_CTL_OTP_REPSTART       (1 << 16)
#define NVMC_OTP_CTL_DP_CRC_SHIFT       (8)
#define NVMC_OTP_CTL_DP_CRC_MASK        (0xff << NVMC_OTP_CTL_DP_CRC_SHIFT)
#define NVMC_OTP_CTL_ENDIE              (1 << 4)
#define NVMC_OTP_CTL_PGSERRIE           (1 << 3)
#define NVMC_OTP_CTL_MULTI_DATAERRIE    (1 << 2)
#define NVMC_OTP_CTL_DATAERRIE          (1 << 1)
#define NVMC_OTP_CTL_PGLKERRIE          (1 << 0)

/* OTP_STAT register */

#define NVMC_OTP_STAT_PGLKERR_ADDR_SHIFT (16)
#define NVMC_OTP_STAT_PGLKERR_ADDR_MASK \
          (0x1fff << NVMC_OTP_STAT_PGLKERR_ADDR_SHIFT)
#define NVMC_OTP_STAT_BUSY              (1 << 5)    /* OTP busy flag */
#define NVMC_OTP_STAT_ENDF              (1 << 4)
#define NVMC_OTP_STAT_PGSERR            (1 << 3)
#define NVMC_OTP_STAT_MULTI_DATAERRF    (1 << 2)
#define NVMC_OTP_STAT_DATAERRF          (1 << 1)    /* OTP Data error flag */
#define NVMC_OTP_STAT_PGLKERRF          (1 << 0)

/* OTP_USER_CTL0 register */

#define NVMC_OTP_USER_CTL0_DCRP_EFFCTL_LK (1 << 31) /* DCRP_EFFCTL lock bit */
#define NVMC_OTP_USER_CTL0_SCR_EFFCTL_LK (1 << 30)  /* SCR_EFFCTL lock bit */
#define NVMC_OTP_USER_CTL0_SCR_LK       (1 << 29)   /* SCR lock bit */
#define NVMC_OTP_USER_CTL0_SPC_H_LK     (1 << 28)   /* SPC_H lock bit */
#define NVMC_OTP_USER_CTL0_SPC_L_LK     (1 << 27)   /* SPC_L lock bit */
#define NVMC_OTP_USER_CTL0_JTAGNSW_LK   (1 << 26)   /* JTAGNSW lock bit */
#define NVMC_OTP_USER_CTL0_NDBG_LK_SHIFT (24)       /* NDBG lock bit */
#define NVMC_OTP_USER_CTL0_NDBG_LK_MASK \
          (0x3 << NVMC_OTP_USER_CTL0_NDBG_LK_SHIFT)
#define NVMC_OTP_USER_CTL0_DCRP_EFFCTL  (1 << 23)
#define NVMC_OTP_USER_CTL0_SCR_EFFCTL   (1 << 22)
#define NVMC_OTP_USER_CTL0_SCR          (1 << 21)   /* Secure mode enable */
#define NVMC_OTP_USER_CTL0_SPC_H        (1 << 20)
#define NVMC_OTP_USER_CTL0_SPC_L        (1 << 19)
#define NVMC_OTP_USER_CTL0_JTAGNSW      (1 << 18)
#define NVMC_OTP_USER_CTL0_NDBG_SHIFT   (16)
#define NVMC_OTP_USER_CTL0_NDBG_MASK    (0x3 << NVMC_OTP_USER_CTL0_NDBG_SHIFT)
#define NVMC_OTP_USER_CTL0_VFALL_LK     (1 << 10)   /* VFALL lock bit */
#define NVMC_OTP_USER_CTL0_VFIMG_LK     (1 << 9)    /* VFIMG lock bit */
#define NVMC_OTP_USER_CTL0_DISLFI_LK    (1 << 8)    /* DISLFI lock bit */
#define NVMC_OTP_USER_CTL0_VFALL        (1 << 2)
#define NVMC_OTP_USER_CTL0_VFIMG        (1 << 1)
#define NVMC_OTP_USER_CTL0_DISLFI       (1 << 0)

/* OTP_USER_CTL1 register */

#define NVMC_OTP_USER_CTL1_ECNVM_DIE_DISABLE_LK (1 << 14)
#define NVMC_OTP_USER_CTL1_BBREPL_DISABLE_LK (1 << 13)
#define NVMC_OTP_USER_CTL1_SWAP_DISABLE_LK (1 << 12)
#define NVMC_OTP_USER_CTL1_DIE_MODE_LOCK_LK (1 << 11)
#define NVMC_OTP_USER_CTL1_DIE_EN_LK    (1 << 10)   /* DIE_EN lock bit */
#define NVMC_OTP_USER_CTL1_REPAIR_DISABLE_LK (1 << 9)
#define NVMC_OTP_USER_CTL1_UPDATE_DISABLE_LK (1 << 8)
#define NVMC_OTP_USER_CTL1_ECNVM_DIE_DISABLE (1 << 6)
#define NVMC_OTP_USER_CTL1_BBREPL_DISABLE (1 << 5)
#define NVMC_OTP_USER_CTL1_SWAP_DISABLE (1 << 4)
#define NVMC_OTP_USER_CTL1_DIE_MODE_LOCK (1 << 3)
#define NVMC_OTP_USER_CTL1_DIE_EN       (1 << 2)
#define NVMC_OTP_USER_CTL1_REPAIR_DISABLE (1 << 1)
#define NVMC_OTP_USER_CTL1_UPDATE_DISABLE (1 << 0)

/* OTP_USER_CTL2 register */

#define NVMC_OTP_USER_CTL2_SCR_AREA_END_SHIFT (16)
#define NVMC_OTP_USER_CTL2_SCR_AREA_END_MASK \
          (0x1ff << NVMC_OTP_USER_CTL2_SCR_AREA_END_SHIFT)
#define NVMC_OTP_USER_CTL2_CNVM_SCR_EN  (1 << 15)
#define NVMC_OTP_USER_CTL2_ECNVM_BANK0_SCR_EN (1 << 14)
#define NVMC_OTP_USER_CTL2_ECNVM_BANK1_SCR_EN (1 << 13)
#define NVMC_OTP_USER_CTL2_SCR_AREA_START_SHIFT (0)
#define NVMC_OTP_USER_CTL2_SCR_AREA_START_MASK \
          (0x1ff << NVMC_OTP_USER_CTL2_SCR_AREA_START_SHIFT)

/* OTP_USER_CTL3 register */

#define NVMC_OTP_USER_CTL3_DCRP_AREA_END_SHIFT (16)
#define NVMC_OTP_USER_CTL3_DCRP_AREA_END_MASK \
          (0x1ff << NVMC_OTP_USER_CTL3_DCRP_AREA_END_SHIFT)
#define NVMC_OTP_USER_CTL3_CNVM_DCRP_EN (1 << 15)
#define NVMC_OTP_USER_CTL3_ECNVM_BANK0_DCRP_EN (1 << 14)
#define NVMC_OTP_USER_CTL3_ECNVM_BANK1_DCRP_EN (1 << 13)
#define NVMC_OTP_USER_CTL3_DCRP_AREA_START_SHIFT (0)
#define NVMC_OTP_USER_CTL3_DCRP_AREA_START_MASK \
          (0x1ff << NVMC_OTP_USER_CTL3_DCRP_AREA_START_SHIFT)

/* OTP_USER_CTL4 register */

#define NVMC_OTP_USER_CTL4_CNVM_DCRP_ENLK (1 << 12)
#define NVMC_OTP_USER_CTL4_ECNVM_BANK0_DCRP_ENLK (1 << 11)
#define NVMC_OTP_USER_CTL4_ECNVM_BANK1_DCRP_ENLK (1 << 10)
#define NVMC_OTP_USER_CTL4_CNVM_SCR_ENLK (1 << 6)
#define NVMC_OTP_USER_CTL4_ECNVM_BANK0_SCR_ENLK (1 << 5)
#define NVMC_OTP_USER_CTL4_ECNVM_BANK1_SCR_ENLK (1 << 4)
#define NVMC_OTP_USER_CTL4_AES_KEY_ON   (1 << 3)
#define NVMC_OTP_USER_CTL4_DCRP_AREALK  (1 << 2)
#define NVMC_OTP_USER_CTL4_SCR_AREALK   (1 << 1)
#define NVMC_OTP_USER_CTL4_DPLK         (1 << 0)

/* OTP_USER_CTL5 register */

#define NVMC_OTP_USER_CTL5_DUMMY1_LK_SHIFT (24)     /* DUMMY1 lock bit */
#define NVMC_OTP_USER_CTL5_DUMMY1_LK_MASK \
          (0xff << NVMC_OTP_USER_CTL5_DUMMY1_LK_SHIFT)
#define NVMC_OTP_USER_CTL5_DUMMY1_SHIFT (16)
#define NVMC_OTP_USER_CTL5_DUMMY1_MASK \
          (0xff << NVMC_OTP_USER_CTL5_DUMMY1_SHIFT)
#define NVMC_OTP_USER_CTL5_DUMMY0_LK_SHIFT (8)      /* DUMMY0 lock bit */
#define NVMC_OTP_USER_CTL5_DUMMY0_LK_MASK \
          (0xff << NVMC_OTP_USER_CTL5_DUMMY0_LK_SHIFT)
#define NVMC_OTP_USER_CTL5_DUMMY0_SHIFT (0)
#define NVMC_OTP_USER_CTL5_DUMMY0_MASK \
          (0xff << NVMC_OTP_USER_CTL5_DUMMY0_SHIFT)

/* OTP_USER_CTL5 register */

#define OTP_AXI_PROGRAM_DATA_DUMMY1_LK_SHIFT (8)    /* DUMMY1 lock bit */
#define OTP_AXI_PROGRAM_DATA_DUMMY1_LK_MASK \
          (0xff << OTP_AXI_PROGRAM_DATA_DUMMY1_LK_SHIFT)
#define OTP_AXI_PROGRAM_DATA_DUMMY1_SHIFT (0)
#define OTP_AXI_PROGRAM_DATA_DUMMY1_MASK \
          (0xff << OTP_AXI_PROGRAM_DATA_DUMMY1_SHIFT)
#define OTP_AXI_PROGRAM_DATA_DUMMY0_LK_SHIFT (8)    /* DUMMY0 lock bit */
#define OTP_AXI_PROGRAM_DATA_DUMMY0_LK_MASK \
          (0xff << OTP_AXI_PROGRAM_DATA_DUMMY0_LK_SHIFT)
#define OTP_AXI_PROGRAM_DATA_DUMMY0_SHIFT (0)
#define OTP_AXI_PROGRAM_DATA_DUMMY0_MASK \
          (0xff << OTP_AXI_PROGRAM_DATA_DUMMY0_SHIFT)

/* OTP memory (AXI access at GD32H7_OTP_BASE): 208 16-bit words, word n at
 * GD32H7_OTP_BASE + n * NVMC_OTP_STRIDE, read and programmed one 16-bit
 * access at a time (GD32H77x_78x firmware library, AN310 2.2.5, user
 * manual 7.3.16):
 *
 *   words  0..9    configuration, loaded into NVMC_OTP_USER_CTL0..5 (word
 *                  2k is the low half of a register, 2k + 1 the high
 *                  half, the OTP_AXI_PROGRAM_DATA_* fields above)
 *   words 10..13   debug password (8 bytes), write only
 *   words 14..21   AES key (16 bytes), write only
 *   words 22..207  user data (372 bytes); words 22..37 hold the hash of
 *                  the public key (32 bytes in the user manual)
 *
 * Each word of user data has 8 data bits (7..0) and their 8 lock bits
 * (15..8): the lock of data bit n is bit n + 8.  A lock bit set to 1 never
 * goes back, and a locked data bit cannot change (PGLKERRF).
 */

#define NVMC_OTP_STRIDE                 0x20
#define NVMC_OTP_NWORDS                 208

#define NVMC_OTP_CFG_CTL0_LO            0    /* NVMC_OTP_USER_CTL0[15:0] */
#define NVMC_OTP_CFG_CTL0_HI            1    /* NVMC_OTP_USER_CTL0[31:16] */
#define NVMC_OTP_CFG_CTL1_LO            2    /* NVMC_OTP_USER_CTL1[15:0] */
#define NVMC_OTP_CFG_CTL2_LO            3    /* NVMC_OTP_USER_CTL2[15:0] */
#define NVMC_OTP_CFG_CTL2_HI            4    /* NVMC_OTP_USER_CTL2[31:16] */
#define NVMC_OTP_CFG_CTL3_LO            5    /* NVMC_OTP_USER_CTL3[15:0] */
#define NVMC_OTP_CFG_CTL3_HI            6    /* NVMC_OTP_USER_CTL3[31:16] */
#define NVMC_OTP_CFG_CTL4_LO            7    /* NVMC_OTP_USER_CTL4[15:0] */
#define NVMC_OTP_CFG_CTL5_LO            8    /* NVMC_OTP_USER_CTL5[15:0] */
#define NVMC_OTP_CFG_CTL5_HI            9    /* NVMC_OTP_USER_CTL5[31:16] */
#define NVMC_OTP_DBGPSWD_WORD           10
#define NVMC_OTP_DBGPSWD_NWORDS         4
#define NVMC_OTP_AESKEY_WORD            14
#define NVMC_OTP_AESKEY_NWORDS          8
#define NVMC_OTP_USER_WORD              22
#define NVMC_OTP_USER_NWORDS            186
#define NVMC_OTP_HASH_WORD              22
#define NVMC_OTP_HASH_NWORDS            16

#define NVMC_OTP_USER_DATA_MASK         0x00ff  /* Data bits of a word */
#define NVMC_OTP_USER_LOCK_MASK         0xff00  /* Their lock bits */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H77X_78X_NVMC_H */
