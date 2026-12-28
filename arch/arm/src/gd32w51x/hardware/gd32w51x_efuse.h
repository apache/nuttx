/****************************************************************************
 * arch/arm/src/gd32w51x/hardware/gd32w51x_efuse.h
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

#ifndef __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_EFUSE_H
#define __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_EFUSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32w51x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32W51X_EFUSE_CS_OFFSET       0x0000  /* Control and status */
#define GD32W51X_EFUSE_ADDR_OFFSET     0x0004  /* Address */
#define GD32W51X_EFUSE_CTL_OFFSET      0x0008  /* Control */
#define GD32W51X_EFUSE_TZCTL_OFFSET    0x000c  /* TrustZone control */
#define GD32W51X_EFUSE_FPCTL_OFFSET    0x0010  /* Flash protection */
#define GD32W51X_EFUSE_USERCTL_OFFSET  0x0014  /* User control */
#define GD32W51X_EFUSE_AESKEY_OFFSET   0x0024  /* AES key (4 words) */
#define GD32W51X_EFUSE_ROTPK_OFFSET    0x0034  /* RoTPK key (8 words) */
#define GD32W51X_EFUSE_DP_OFFSET       0x0054  /* Debug password (2) */
#define GD32W51X_EFUSE_IAK_OFFSET      0x005c  /* IAK or GSSA (16) */
#define GD32W51X_EFUSE_PUID_OFFSET     0x009c  /* Product UID (4) */
#define GD32W51X_EFUSE_HUK_OFFSET      0x00ac  /* Hardware key (4) */
#define GD32W51X_EFUSE_RFDATA_OFFSET   0x00bc  /* RF data (12) */
#define GD32W51X_EFUSE_USER_OFFSET     0x00ec  /* User data (8) */

/* Register addresses *******************************************************/

#define GD32W51X_EFUSE_CS       (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_CS_OFFSET)
#define GD32W51X_EFUSE_ADDR     (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_ADDR_OFFSET)
#define GD32W51X_EFUSE_CTL      (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_CTL_OFFSET)
#define GD32W51X_EFUSE_TZCTL    (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_TZCTL_OFFSET)
#define GD32W51X_EFUSE_FPCTL    (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_FPCTL_OFFSET)
#define GD32W51X_EFUSE_USERCTL  (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_USERCTL_OFFSET)
#define GD32W51X_EFUSE_AESKEY   (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_AESKEY_OFFSET)
#define GD32W51X_EFUSE_ROTPK    (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_ROTPK_OFFSET)
#define GD32W51X_EFUSE_DP       (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_DP_OFFSET)
#define GD32W51X_EFUSE_IAK      (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_IAK_OFFSET)
#define GD32W51X_EFUSE_PUID     (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_PUID_OFFSET)
#define GD32W51X_EFUSE_HUK      (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_HUK_OFFSET)
#define GD32W51X_EFUSE_RFDATA   (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_RFDATA_OFFSET)
#define GD32W51X_EFUSE_USER     (GD32W51X_EFUSE_BASE + \
                                 GD32W51X_EFUSE_USER_OFFSET)

/* Register bit definitions *************************************************/

/* Control and status register */

#define EFUSE_CS_EFSTR               (1 << 0)  /* Start the operation */
#define EFUSE_CS_EFRW                (1 << 1)  /* 0: read, 1: program */
#define EFUSE_CS_IAKSEL              (1 << 15) /* IAK registers hold GSSA */
#define EFUSE_CS_PGIF                (1 << 16) /* Program complete */
#define EFUSE_CS_RDIF                (1 << 17) /* Read complete */
#define EFUSE_CS_OBERIF              (1 << 18) /* Overstep boundary error */
#define EFUSE_CS_PGIE                (1 << 20) /* PGIF interrupt enable */
#define EFUSE_CS_RDIE                (1 << 21) /* RDIF interrupt enable */
#define EFUSE_CS_OBERIE              (1 << 22) /* OBERIF interrupt enable */
#define EFUSE_CS_PGIC                (1 << 24) /* Clear PGIF */
#define EFUSE_CS_RDIC                (1 << 25) /* Clear RDIF */
#define EFUSE_CS_OBERIC              (1 << 26) /* Clear OBERIF */

/* Address register */

#define EFUSE_ADDR_EFADDR_SHIFT      (0)       /* Bits 0-7: First byte */
#define EFUSE_ADDR_EFSIZE_SHIFT      (8)       /* Bits 8-14: Bytes */

/* Control register (byte 0 of the efuse) */

#define EFUSE_CTL_EFSB               (1 << 0)  /* Boot from secure boot */
#define EFUSE_CTL_EFBOOTLK           (1 << 1)  /* Lock this register */
#define EFUSE_CTL_EFBOOT1            (1 << 2)  /* BOOT1 value */
#define EFUSE_CTL_SWBOOT1            (1 << 3)  /* BOOT1 from the efuse */
#define EFUSE_CTL_EFBOOT0            (1 << 4)  /* BOOT0 value */
#define EFUSE_CTL_SWBOOT0            (1 << 5)  /* BOOT0 from the efuse */

/* TrustZone control register (byte 1 of the efuse) */

#define EFUSE_TZCTL_TZEN             (1 << 0)  /* TrustZone enable */
#define EFUSE_TZCTL_NDBG             (1 << 1)  /* No debug */
#define EFUSE_TZCTL_ROTLK            (1 << 2)  /* Lock the RoTPK key */
#define EFUSE_TZCTL_RFLK             (1 << 3)  /* Lock the RF data */
#define EFUSE_TZCTL_IGLK             (1 << 4)  /* Lock the IAK/GSSA */
#define EFUSE_TZCTL_DPLK             (1 << 5)  /* Lock the debug password */
#define EFUSE_TZCTL_VFIMG            (1 << 6)  /* Verify the image */
#define EFUSE_TZCTL_VFCERT           (1 << 7)  /* Verify the certificate */

/* User control register (byte 3 of the efuse) */

#define EFUSE_USERCTL_HWDG           (1 << 0)  /* Software watchdog */
#define EFUSE_USERCTL_NRSTSTDBY      (1 << 1)  /* Reset for standby */
#define EFUSE_USERCTL_NRSTDPSLP      (1 << 2)  /* Reset for deep-sleep */
#define EFUSE_USERCTL_EFOPLK         (1 << 3)  /* Lock bytes 2 and 3 */
#define EFUSE_USERCTL_AESEN          (1 << 5)  /* Lock and use the AES key */
#define EFUSE_USERCTL_UDLK           (1 << 6)  /* Lock the user data */

/* Layout of the efuse, in bytes ********************************************/

#define EFUSE_NBYTES                 256

#define EFUSE_CTL_BYTE               0
#define EFUSE_CTL_NBYTES             1
#define EFUSE_TZCTL_BYTE             1
#define EFUSE_TZCTL_NBYTES           1
#define EFUSE_FPCTL_BYTE             2
#define EFUSE_FPCTL_NBYTES           1
#define EFUSE_USERCTL_BYTE           3
#define EFUSE_USERCTL_NBYTES         1
#define EFUSE_AESKEY_BYTE            16
#define EFUSE_AESKEY_NBYTES          16
#define EFUSE_ROTPK_BYTE             32
#define EFUSE_ROTPK_NBYTES           32
#define EFUSE_DP_BYTE                64
#define EFUSE_DP_NBYTES              8
#define EFUSE_IAK_BYTE               72
#define EFUSE_IAK_NBYTES             64
#define EFUSE_PUID_BYTE              136
#define EFUSE_PUID_NBYTES            16
#define EFUSE_HUK_BYTE               152
#define EFUSE_HUK_NBYTES             16
#define EFUSE_RFDATA_BYTE            168
#define EFUSE_RFDATA_NBYTES          48
#define EFUSE_USER_BYTE              216
#define EFUSE_USER_NBYTES            32
#define EFUSE_VREFINT_BYTE           246 /* Factory, in the user data */

#endif /* __ARCH_ARM_SRC_GD32W51X_HARDWARE_GD32W51X_EFUSE_H */
