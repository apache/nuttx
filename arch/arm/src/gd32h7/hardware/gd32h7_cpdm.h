/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_cpdm.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CPDM_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CPDM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Base addresses: each CPDM follows the controller whose clock it delays.
 * The OSPI ones exist on the GD32H77x/78x only.
 */

#define GD32H7_CPDM_SDIO0_BASE    (GD32H7_SDIO0_BASE + 0x1000)
#define GD32H7_CPDM_SDIO1_BASE    (GD32H7_SDIO1_BASE + 0x0400)
#define GD32H7_CPDM_OSPI0_BASE    (GD32H7_OSPI0_BASE + 0x1000)
#define GD32H7_CPDM_OSPI1_BASE    (GD32H7_OSPI1_BASE + 0x1000)

/* Register offsets *********************************************************/

#define GD32H7_CPDM_CTL_OFFSET    0x0000  /* Control register */
#define GD32H7_CPDM_CFG_OFFSET    0x0004  /* Configuration register */

/* Register addresses *******************************************************/

#define GD32H7_CPDM_CTL(b)        ((b) + GD32H7_CPDM_CTL_OFFSET)
#define GD32H7_CPDM_CFG(b)        ((b) + GD32H7_CPDM_CFG_OFFSET)

/* Register bit definitions *************************************************/

/* Control register */

#define CPDM_CTL_CPDMEN           (1 << 0)  /* CPDM enable */
#define CPDM_CTL_DLSEN            (1 << 1)  /* Delay line sample enable */

/* Configuration register */

#define CPDM_CFG_CPSEL_SHIFT      (0)       /* Bits 0-3: Output clock phase */
#define CPDM_CFG_CPSEL_MASK       (0xf << CPDM_CFG_CPSEL_SHIFT)
#define CPDM_CFG_CPSEL_MAX        12
#define CPDM_CFG_DLSTCNT_SHIFT    (8)       /* Bits 8-14: Steps per unit */
#define CPDM_CFG_DLSTCNT_MASK     (0x7f << CPDM_CFG_DLSTCNT_SHIFT)
#define CPDM_CFG_DLSTCNT_MAX      127
#define CPDM_CFG_DLLEN_SHIFT      (16)      /* Bits 16-27: Delay line length */
#define CPDM_CFG_DLLEN_MASK       (0xfff << CPDM_CFG_DLLEN_SHIFT)
#define CPDM_CFG_DLLENF           (1 << 31) /* Delay line length valid */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CPDM_H */
