/****************************************************************************
 * drivers/net/phy/nxp/tja1120.h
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

#ifndef __DRIVERS_NET_PHY_NXP_TJA1120_H
#define __DRIVERS_NET_PHY_NXP_TJA1120_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/net/mii.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* PHY identifier (MMD1 registers 2/3).  The low nibble is the revision. */

#define TJA1120_PHY_ID             0x001bb030
#define TJA1120_PHY_ID_MASK        0xfffffff0

/* MMD device addresses */

#define TJA1120_MMD_PMA            MII_MMD_PMAPMD  /* 1 */
#define TJA1120_MMD_PCS            MII_MMD_PCS     /* 3 */
#define TJA1120_MMD_VEND1          MII_MMD_VEND1   /* 30 */

/* Vendor registers (MMD30) */

#define TJA1120_DEVICE_ID3         0x0004
#define TJA1120_DEVICE_CONTROL     0x0040
#define TJA1120_DEVICE_CONFIG      0x0048
#define TJA1120_PORT_CONTROL       0x8040
#define TJA1120_PORT_ABILITIES     0x8046
#define TJA1120_PHY_CONTROL        0x8100
#define TJA1120_PHY_CONFIG         0x8108
#define TJA1120_PORT_INFRA_CTRL    0xac00

/* Interrupt registers (MMD30) */

#define TJA1120_PHY_IRQ_SOURCES    0x80a0
#define TJA1120_PHY_IRQ_ENABLES    0x80a1
#define TJA1120_PHY_IRQ_STATUS     0x80a2
#define TJA1120_PHY_CAT_IRQ_EN     0x8081
#define TJA1120_GLB_INFRA_IRQ_ACK  0x2c08
#define TJA1120_GLB_INFRA_IRQ_EN   0x2c0a
#define TJA1120_GLB_INFRA_IRQ_STAT 0x2c0c
#define TJA1120_GLOBAL_FUSA_STATUS 0x1202

/* PCS registers (MMD3) */

#define TJA1120_PCS_STATUS1        0x0001
#define TJA1120_PCS_LINK_STATUS    (1 << 2)

/* DEVICE_CONTROL (MMD30 0x0040) */

#define TJA1120_DEVCTRL_RESET      (1 << 15)
#define TJA1120_DEVCTRL_GLOBAL_EN  (1 << 14)
#define TJA1120_DEVCTRL_SUPER_EN   (1 << 13)

/* PORT_CONTROL / PHY_CONTROL / PORT_INFRA_CONTROL */

#define TJA1120_CONFIG_EN          (1 << 14)

/* PHY_CONFIG (MMD30 0x8108) */

#define TJA1120_PHYCFG_AUTO        (1 << 0)

/* PHY_CONTROL (MMD30 0x8100) */

#define TJA1120_PHYCTRL_START_OP   (1 << 0)

/* DEVICE_ID3 (MMD30 0x0004) */

#define TJA1120_ID3_SAMPLE_TYPE(v) (((v) >> 8) & 0x0f)
#define TJA1120_ID3_SILICON(v)     (((v) >> 12) & 0x0f)
#define TJA1120_SAMPLE_TYPE_ES     0x9

/* PORT_ABILITIES (MMD30 0x8046) */

#define TJA1120_ABIL_MACSEC        (1 << 5)
#define TJA1120_ABIL_SGMII         (1 << 0)

/* SGMII basic control (MMD30 0xB000); used only by the ES errata path. */

#define TJA1120_SGMII_BASIC_CTRL   0xb000
#define TJA1120_SGMII_LPM          (1 << 11)

/* PHY functional interrupts */

#define TJA1120_IRQ_LINK_STATUS    (1 << 1)
#define TJA1120_IRQ_LINK_AVAIL     (1 << 2)
#define TJA1120_PHY_CAT_FUNC_EN    (1 << 4)

/* All defined PHY functional source bits: 1-6, 13-15. */

#define TJA1120_IRQ_ALL            0xe07e

/* GLOBAL_INFRA_IRQ */

#define TJA1120_IRQ_DEV_BOOT_DONE  (1 << 1)

/* GLOBAL_FUSA_STATUS (MMD30 0x1202) */

#define TJA1120_FUSA_MASK          0xc000
#define TJA1120_FUSA_SHIFT         14
#define TJA1120_FUSA_NOT_COMPLETED 0
#define TJA1120_FUSA_PASS          2
#define TJA1120_FUSA_FAIL          1

/* Timing (microseconds) */

#define TJA1120_RESET_SETTLE_US    2000
#define TJA1120_RESET_POLL_US      20000
#define TJA1120_RESET_TIMEOUT_US   240000
#define TJA1120_CONFIG_ENABLE_US   450

#endif /* __DRIVERS_NET_PHY_NXP_TJA1120_H */
