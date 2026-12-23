/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_gpsi.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPSI_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPSI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* General parallel slave interface (GPSI), GD32H77x/78x only.  It shares
 * the pins, the interrupt vector and the reset with the DCI.
 */

/* Register offsets *********************************************************/

#define GD32H7_GPSI_CTL_OFFSET    0x0000  /* Control */
#define GD32H7_GPSI_STAT_OFFSET   0x0004  /* Status */
#define GD32H7_GPSI_INTF_OFFSET   0x0008  /* Raw interrupt flags */
#define GD32H7_GPSI_INTEN_OFFSET  0x000c  /* Interrupt enable */
#define GD32H7_GPSI_MINTF_OFFSET  0x0010  /* Masked interrupt flags */
#define GD32H7_GPSI_INTC_OFFSET   0x0014  /* Interrupt flag clear */
#define GD32H7_GPSI_DATA_OFFSET   0x0028  /* Data */

/* Register addresses *******************************************************/

#define GD32H7_GPSI_CTL           (GD32H7_GPSI_BASE + GD32H7_GPSI_CTL_OFFSET)
#define GD32H7_GPSI_STAT          (GD32H7_GPSI_BASE + GD32H7_GPSI_STAT_OFFSET)
#define GD32H7_GPSI_INTF          (GD32H7_GPSI_BASE + GD32H7_GPSI_INTF_OFFSET)
#define GD32H7_GPSI_INTEN         (GD32H7_GPSI_BASE + GD32H7_GPSI_INTEN_OFFSET)
#define GD32H7_GPSI_MINTF         (GD32H7_GPSI_BASE + GD32H7_GPSI_MINTF_OFFSET)
#define GD32H7_GPSI_INTC          (GD32H7_GPSI_BASE + GD32H7_GPSI_INTC_OFFSET)
#define GD32H7_GPSI_DATA          (GD32H7_GPSI_BASE + GD32H7_GPSI_DATA_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define GPSI_CTL_CKPL             (1 << 5)   /* Bit 5: Clock polarity */
#define GPSI_CTL_DPL              (1 << 6)   /* Bit 6: DE active high */
#define GPSI_CTL_RPL              (1 << 8)   /* Bit 8: RDY active high */
#define GPSI_CTL_GPSIF_SHIFT      (10)       /* Bits 10-11: Data width */
#define GPSI_CTL_GPSIF_MASK       (3 << GPSI_CTL_GPSIF_SHIFT)
#  define GPSI_CTL_GPSIF_8LINES   (0 << GPSI_CTL_GPSIF_SHIFT)
#  define GPSI_CTL_GPSIF_16LINES  (3 << GPSI_CTL_GPSIF_SHIFT)
#define GPSI_CTL_GPSIEN           (1 << 14)  /* Bit 14: GPSI enable */
#define GPSI_CTL_SIGCFG_SHIFT     (18)       /* Bits 18-20: DE and RDY */
#define GPSI_CTL_SIGCFG_MASK      (7 << GPSI_CTL_SIGCFG_SHIFT)
#  define GPSI_CTL_SIGCFG(n)      ((uint32_t)(n) << GPSI_CTL_SIGCFG_SHIFT)
#define GPSI_CTL_DMAEN            (1 << 30)  /* Bit 30: DMA enable */
#define GPSI_CTL_DIRSEL           (1 << 31)  /* Bit 31: Transmit mode */

/* Status register */

#define GPSI_STAT_4BRF            (1 << 2)   /* Bit 2: FIFO has 4 bytes */
#define GPSI_STAT_1BRF            (1 << 3)   /* Bit 3: FIFO has 1 byte */
#define GPSI_STAT_2BRF            (1 << 4)   /* Bit 4: FIFO has 2 bytes */

/* Interrupt registers INTF, INTEN, MINTF and INTC */

#define GPSI_INT_OU               (1 << 1)   /* Bit 1: Overrun/underrun */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_GPSI_H */
