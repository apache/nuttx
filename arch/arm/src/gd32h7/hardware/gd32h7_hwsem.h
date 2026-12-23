/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_hwsem.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HWSEM_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HWSEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define GD32H7_HWSEM_NSEMS          32

/* Register offsets *********************************************************/

#define GD32H7_HWSEM_CTL_OFFSET(x)  (0x0000 + 4 * (x)) /* Control x */
#define GD32H7_HWSEM_RLK_OFFSET(x)  (0x0080 + 4 * (x)) /* Read lock x */
#define GD32H7_HWSEM_INTEN_OFFSET   0x0100             /* Interrupt enable */
#define GD32H7_HWSEM_INTC_OFFSET    0x0104             /* Interrupt flag clear */
#define GD32H7_HWSEM_STAT_OFFSET    0x0108             /* Status */
#define GD32H7_HWSEM_INTF_OFFSET    0x010c             /* Interrupt flag */
#define GD32H7_HWSEM_UNLK_OFFSET    0x0140             /* Unlock all */
#define GD32H7_HWSEM_KEY_OFFSET     0x0144             /* Unlock all key */

/* Register addresses *******************************************************/

#define GD32H7_HWSEM_CTL(x)         (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_CTL_OFFSET(x))
#define GD32H7_HWSEM_RLK(x)         (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_RLK_OFFSET(x))
#define GD32H7_HWSEM_INTEN          (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_INTEN_OFFSET)
#define GD32H7_HWSEM_INTC           (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_INTC_OFFSET)
#define GD32H7_HWSEM_STAT           (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_STAT_OFFSET)
#define GD32H7_HWSEM_INTF           (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_INTF_OFFSET)
#define GD32H7_HWSEM_UNLK           (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_UNLK_OFFSET)
#define GD32H7_HWSEM_KEY            (GD32H7_HWSEM_BASE + \
                                     GD32H7_HWSEM_KEY_OFFSET)

/* Register bit definitions *************************************************/

/* Control x and read lock x registers */

#define HWSEM_CTL_PID_SHIFT         (0)       /* Bits 0-7: Process ID */
#define HWSEM_CTL_PID_MASK          (0xff << HWSEM_CTL_PID_SHIFT)
#define HWSEM_CTL_MID_SHIFT         (8)       /* Bits 8-11: Bus master ID */
#define HWSEM_CTL_MID_MASK          (0xf << HWSEM_CTL_MID_SHIFT)
#define HWSEM_CTL_LK                (1 << 31) /* Locked */

/* Interrupt enable, flag clear, status and flag registers: one bit per
 * semaphore, set when the semaphore is released.
 */

#define HWSEM_SEM(x)                (1 << (x))

/* Unlock all register */

#define HWSEM_UNLK_MID_SHIFT        (8)       /* Bits 8-11: Bus master ID */
#define HWSEM_UNLK_MID_MASK         (0xf << HWSEM_UNLK_MID_SHIFT)
#define HWSEM_UNLK_KEY_SHIFT        (16)      /* Bits 16-31: Key */
#define HWSEM_UNLK_KEY_MASK         (0xffff << HWSEM_UNLK_KEY_SHIFT)

/* Key register */

#define HWSEM_KEY_SHIFT             (16)      /* Bits 16-31: Key */
#define HWSEM_KEY_MASK              (0xffff << HWSEM_KEY_SHIFT)

/* Bus master IDs.  Only the Cortex-M7 (0xb) can lock and unlock. */

#define HWSEM_MID_CM7               0xb

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_HWSEM_H */
