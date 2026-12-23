/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_mdio.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDIO_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* MDIO slave (clause 45).  The GD32H77x/78x adds CTL.ROVEN.  Every
 * register is accessed by word.
 */

/* Register offsets *********************************************************/

#define GD32H7_MDIO_CTL_OFFSET    0x0000  /* Control */
#define GD32H7_MDIO_RFRM_OFFSET   0x0004  /* Received frame information */
#define GD32H7_MDIO_RDATA_OFFSET  0x0008  /* Received data */
#define GD32H7_MDIO_RADDR_OFFSET  0x000c  /* Received address */
#define GD32H7_MDIO_TDATA_OFFSET  0x0010  /* Transfer data */
#define GD32H7_MDIO_CFG_OFFSET    0x0014  /* Configuration */
#define GD32H7_MDIO_STAT_OFFSET   0x0018  /* Status */
#define GD32H7_MDIO_INTEN_OFFSET  0x001c  /* Interrupt enable */
#define GD32H7_MDIO_PIN_OFFSET    0x0020  /* Pin value */
#define GD32H7_MDIO_TO_OFFSET     0x0024  /* Timeout */

/* Register addresses *******************************************************/

#define GD32H7_MDIO_CTL    (GD32H7_MDIO_BASE + GD32H7_MDIO_CTL_OFFSET)
#define GD32H7_MDIO_RFRM   (GD32H7_MDIO_BASE + GD32H7_MDIO_RFRM_OFFSET)
#define GD32H7_MDIO_RDATA  (GD32H7_MDIO_BASE + GD32H7_MDIO_RDATA_OFFSET)
#define GD32H7_MDIO_RADDR  (GD32H7_MDIO_BASE + GD32H7_MDIO_RADDR_OFFSET)
#define GD32H7_MDIO_TDATA  (GD32H7_MDIO_BASE + GD32H7_MDIO_TDATA_OFFSET)
#define GD32H7_MDIO_CFG    (GD32H7_MDIO_BASE + GD32H7_MDIO_CFG_OFFSET)
#define GD32H7_MDIO_STAT   (GD32H7_MDIO_BASE + GD32H7_MDIO_STAT_OFFSET)
#define GD32H7_MDIO_INTEN  (GD32H7_MDIO_BASE + GD32H7_MDIO_INTEN_OFFSET)
#define GD32H7_MDIO_PIN    (GD32H7_MDIO_BASE + GD32H7_MDIO_PIN_OFFSET)
#define GD32H7_MDIO_TO     (GD32H7_MDIO_BASE + GD32H7_MDIO_TO_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define MDIO_CTL_SWRST            (1 << 0)   /* Bit 0: Reset the MDIO block */
#define MDIO_CTL_PHYB             (1 << 1)   /* Bit 1: 3-bit PHY address */
#define MDIO_CTL_ROVEN            (1 << 2)   /* Bit 2: H77x: overwrite */

/* Received frame information register */

#define MDIO_RFRM_ROP_SHIFT       (0)        /* Bits 0-1: OP */
#define MDIO_RFRM_ROP_MASK        (3 << MDIO_RFRM_ROP_SHIFT)
#define MDIO_RFRM_RPHY_SHIFT      (2)        /* Bits 2-6: PHYADR */
#define MDIO_RFRM_RPHY_MASK       (0x1f << MDIO_RFRM_RPHY_SHIFT)
#define MDIO_RFRM_RDEV_SHIFT      (7)        /* Bits 7-11: DEVADD */
#define MDIO_RFRM_RDEV_MASK       (0x1f << MDIO_RFRM_RDEV_SHIFT)
#define MDIO_RFRM_RTA_SHIFT       (12)       /* Bits 12-13: TA */
#define MDIO_RFRM_RTA_MASK        (3 << MDIO_RFRM_RTA_SHIFT)

/* Received data, received address and transfer data registers */

#define MDIO_DATA_MASK            0xffff     /* Bits 0-15 */

/* Configuration register */

#define MDIO_CFG_PHYSW_SHIFT      (0)        /* Bits 0-4: Software PHYADR */
#define MDIO_CFG_PHYSW_MASK       (0x1f << MDIO_CFG_PHYSW_SHIFT)
#  define MDIO_CFG_PHYSW(n)       ((uint32_t)(n) << MDIO_CFG_PHYSW_SHIFT)
#define MDIO_CFG_EPHYSEL_SHIFT    (5)        /* Bits 5-9: PHYADR bit source */
#define MDIO_CFG_EPHYSEL_MASK     (0x1f << MDIO_CFG_EPHYSEL_SHIFT)
#  define MDIO_CFG_EPHYSEL(n)     ((uint32_t)(n) << MDIO_CFG_EPHYSEL_SHIFT)
#define MDIO_CFG_EDEVADD_SHIFT    (10)       /* Bits 10-14: Expected DEVADD */
#define MDIO_CFG_EDEVADD_MASK     (0x1f << MDIO_CFG_EDEVADD_SHIFT)
#  define MDIO_CFG_EDEVADD(n)     ((uint32_t)(n) << MDIO_CFG_EDEVADD_SHIFT)

/* Status and interrupt enable registers.  Bits 0-9 of the status register
 * are cleared when it is read.
 */

#define MDIO_INT_WRFRM            (1 << 0)   /* Bit 0: Write data frame */
#define MDIO_INT_ADDRFRM          (1 << 1)   /* Bit 1: Address frame */
#define MDIO_INT_RDINCFRM         (1 << 2)   /* Bit 2: Post read increment */
#define MDIO_INT_RDFRM            (1 << 3)   /* Bit 3: Read data frame */
#define MDIO_INT_DEVM             (1 << 4)   /* Bit 4: DEVADD match */
#define MDIO_INT_DEVNM            (1 << 5)   /* Bit 5: DEVADD mismatch */
#define MDIO_INT_PHYM             (1 << 6)   /* Bit 6: PHYADR match */
#define MDIO_INT_PHYNM            (1 << 7)   /* Bit 7: PHYADR mismatch */
#define MDIO_INT_TANM             (1 << 8)   /* Bit 8: TA mismatch */
#define MDIO_INT_TO               (1 << 9)   /* Bit 9: Timeout */
#define MDIO_INT_UDR              (1 << 10)  /* Bit 10: Transmit underrun */
#define MDIO_INT_OVR              (1 << 11)  /* Bit 11: Receive overrun */
#define MDIO_INT_RBNE             (1 << 13)  /* Bit 13: RDATA not empty */

/* Pin value register */

#define MDIO_PIN_PHYPIN_SHIFT     (0)        /* Bits 0-4: MDIO_A0-4 pins */
#define MDIO_PIN_PHYPIN_MASK      (0x1f << MDIO_PIN_PHYPIN_SHIFT)

/* Timeout register */

#define MDIO_TO_TOEN              (1 << 0)   /* Bit 0: Timeout enable */
#define MDIO_TO_TOCNT_SHIFT       (1)        /* Bits 1-16: Timeout, PCLK1 */
#define MDIO_TO_TOCNT_MASK        (0xffff << MDIO_TO_TOCNT_SHIFT)
#  define MDIO_TO_TOCNT(n)        ((uint32_t)(n) << MDIO_TO_TOCNT_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MDIO_H */
