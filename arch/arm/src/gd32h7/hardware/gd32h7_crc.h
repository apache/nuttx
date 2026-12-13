/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_crc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CRC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CRC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define GD32H7_CRC_DATA_OFFSET    0x0000  /* Data register */
#define GD32H7_CRC_FDATA_OFFSET   0x0004  /* Free data register */
#define GD32H7_CRC_CTL_OFFSET     0x0008  /* Control register */
#define GD32H7_CRC_IDATA_OFFSET   0x0010  /* Initialization data register */
#define GD32H7_CRC_POLY_OFFSET    0x0014  /* Polynomial register */

/* Register addresses *******************************************************/

#define GD32H7_CRC_DATA  (GD32H7_CRC_BASE + GD32H7_CRC_DATA_OFFSET)
#define GD32H7_CRC_FDATA (GD32H7_CRC_BASE + GD32H7_CRC_FDATA_OFFSET)
#define GD32H7_CRC_CTL   (GD32H7_CRC_BASE + GD32H7_CRC_CTL_OFFSET)
#define GD32H7_CRC_IDATA (GD32H7_CRC_BASE + GD32H7_CRC_IDATA_OFFSET)
#define GD32H7_CRC_POLY  (GD32H7_CRC_BASE + GD32H7_CRC_POLY_OFFSET)

/* Register bit definitions *************************************************/

/* Data register: 32-bit calculation result.  Reset value is 0xffffffff */

#define CRC_DATA_RESET               0xffffffff

/* Free data register */

#define CRC_FDATA_SHIFT              (0)       /* Bits 0-7: Free data */
#define CRC_FDATA_MASK               (0xff << CRC_FDATA_SHIFT)

/* Control register */

#define CRC_CTL_RST                  (1 << 0)  /* Reset the data register */
#define CRC_CTL_PS_SHIFT             (3)       /* Bits 3-4: Polynomial size */
#define CRC_CTL_PS_MASK              (3 << CRC_CTL_PS_SHIFT)
#  define CRC_CTL_PS_32              (0 << CRC_CTL_PS_SHIFT)
#  define CRC_CTL_PS_16              (1 << CRC_CTL_PS_SHIFT)
#  define CRC_CTL_PS_8               (2 << CRC_CTL_PS_SHIFT)
#  define CRC_CTL_PS_7               (3 << CRC_CTL_PS_SHIFT)
#define CRC_CTL_REV_I_SHIFT          (5)       /* Bits 5-6: Input reverse */
#define CRC_CTL_REV_I_MASK           (3 << CRC_CTL_REV_I_SHIFT)
#define CRC_CTL_REV_O                (1 << 7)  /* Output reverse */

/* Initialization data and polynomial registers: reset values */

#define CRC_IDATA_RESET              0xffffffff
#define CRC_POLY_RESET               0x04c11db7

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_CRC_H */
