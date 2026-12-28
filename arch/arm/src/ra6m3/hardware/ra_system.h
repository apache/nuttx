/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra_system.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <arch/ra6m3/chip.h>
#include "hardware/ra_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define R_SYSTEM_SCKDIVCR_OFFSET          0x0020  /* System Clock Division Control Register (32-bits) */
#define R_SYSTEM_SCKSCR_OFFSET            0x0026  /* System Clock Source Control Register (8-bits) */
#define R_SYSTEM_PLLCCR_OFFSET            0x0028  /* PLL Clock Control Register (16-bits) */
#define R_SYSTEM_PLLCR_OFFSET             0x002a  /* PLL Control Register (8-bits) */
#define R_SYSTEM_MOSCCR_OFFSET            0x0032  /* Main Clock Oscillator Control Register (8-bits) */
#define R_SYSTEM_OSCSF_OFFSET             0x003c  /* Oscillation Stabilization Flag Register (8-bits) */
#define R_SYSTEM_MOSCWTCR_OFFSET          0x00a2  /* Main Clock Oscillator Wait Control Register (8-bits) */
#define R_SYSTEM_PRCR_OFFSET              0x03fe  /* Protect Register (16-bits) */
#define R_SYSTEM_MOMCR_OFFSET             0x0413  /* Main Clock Oscillator Mode Oscillation Control Register (8-bits) */

/* SRAM control registers */

#define R_SRAM_SRAMPRCR_OFFSET            0x0004  /* SRAM Protection Register (8-bits) */
#define R_SRAM_SRAMWTSC_OFFSET            0x0008  /* SRAM Wait State Control Register (8-bits) */

/* Register Addresses *******************************************************/

#define R_SYSTEM_SCKDIVCR                 (R_SYSTEM_BASE + R_SYSTEM_SCKDIVCR_OFFSET)
#define R_SYSTEM_SCKSCR                   (R_SYSTEM_BASE + R_SYSTEM_SCKSCR_OFFSET)
#define R_SYSTEM_PLLCCR                   (R_SYSTEM_BASE + R_SYSTEM_PLLCCR_OFFSET)
#define R_SYSTEM_PLLCR                    (R_SYSTEM_BASE + R_SYSTEM_PLLCR_OFFSET)
#define R_SYSTEM_MOSCCR                   (R_SYSTEM_BASE + R_SYSTEM_MOSCCR_OFFSET)
#define R_SYSTEM_OSCSF                    (R_SYSTEM_BASE + R_SYSTEM_OSCSF_OFFSET)
#define R_SYSTEM_MOSCWTCR                 (R_SYSTEM_BASE + R_SYSTEM_MOSCWTCR_OFFSET)
#define R_SYSTEM_PRCR                     (R_SYSTEM_BASE + R_SYSTEM_PRCR_OFFSET)
#define R_SYSTEM_MOMCR                    (R_SYSTEM_BASE + R_SYSTEM_MOMCR_OFFSET)

#define R_SRAM_SRAMPRCR                   (R_SRAM_BASE + R_SRAM_SRAMPRCR_OFFSET)
#define R_SRAM_SRAMWTSC                   (R_SRAM_BASE + R_SRAM_SRAMWTSC_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* Protect Register (16-bits) */

#define R_SYSTEM_PRCR_PRKEY_SHIFT         (8)       /* 100: PRC Key Code */
#define R_SYSTEM_PRCR_PRKEY_MASK          (0xff)
#define R_SYSTEM_PRCR_PRKEY_VALUE         (0xA5)
#define R_SYSTEM_PRCR_PRC3                (1 <<  3) /* 08: Protect Bit 3 */
#define R_SYSTEM_PRCR_PRC1                (1 <<  1) /* 02: Protect Bit 1 */
#define R_SYSTEM_PRCR_PRC0                (1 <<  0) /* 01: Protect Bit 0 */

/* System Clock Source Control Register (8-bits) */

#define R_SYSTEM_SCKSCR_CKSEL_MASK        (0x07 << 0) /* Bits 2-0: Clock Source Select */

/* System Clock Division Control Register (32-bits) */

#define R_SYSTEM_SCKDIVCR_FCK_MASK        (0x07 << 28) /* Bits 30-28: FCLK Select */
#define R_SYSTEM_SCKDIVCR_ICK_MASK        (0x07 << 24) /* Bits 26-24: ICLK Select */
#define R_SYSTEM_SCKDIVCR_PCKA_MASK       (0x07 << 12) /* Bits 14-12: PCLKA Select */
#define R_SYSTEM_SCKDIVCR_PCKB_MASK       (0x07 << 8)  /* Bits 10-8: PCLKB Select */
#define R_SYSTEM_SCKDIVCR_PCKC_MASK       (0x07 << 4)  /* Bits 6-4: PCLKC Select */
#define R_SYSTEM_SCKDIVCR_PCKD_MASK       (0x07 << 0)  /* Bits 2-0: PCLKD Select */

/* Main Clock Oscillator Mode Oscillation Control Register (8-bits) */

#define R_SYSTEM_MOMCR_AUTODRVEN_SHIFT    (7)          /* Bit 7: Automatic Drive Control Enable */
#define R_SYSTEM_MOMCR_MOSEL_SHIFT        (6)          /* Bit 6: Main Clock Oscillator Source Select */
#define R_SYSTEM_MOMCR_MODRV0_SHIFT       (4)          /* Bits 5-4: Main Clock Oscillator Drive */

/* Main Clock Oscillator Control Register (8-bits) */

#define R_SYSTEM_MOSCCR_MOSTP             (1 << 0)     /* Bit 0: Main Clock Oscillator Stop */

/* Oscillation Stabilization Flag Register (8-bits) */

#define R_SYSTEM_OSCSF_MOSCSF             (1 << 3)     /* Bit 3: Main Clock Oscillator Stabilization */
#define R_SYSTEM_OSCSF_PLLSF              (1 << 5)     /* Bit 5: PLL Stabilization */

/* PLL Control Register (8-bits) */

#define R_SYSTEM_PLLCR_PLLSTP             (1 << 0)     /* Bit 0: PLL Stop */

/* PLL Clock Control Register (16-bits) */

#define R_SYSTEM_PLLCCR_PLIDIV_SHIFT      (0)          /* Bits 1-0: PLL Input Divider */
#define R_SYSTEM_PLLCCR_PLSRCSEL_SHIFT    (4)          /* Bit 4: PLL Source Select */
#define R_SYSTEM_PLLCCR_PLLMUL_SHIFT      (8)          /* Bits 13-8: PLL Multiplier */
#define R_SYSTEM_PLLCCR_PLLMUL_MASK       (0x3f)

/* SRAM Protection Register (8-bits) */

#define R_SRAM_SRAMPRCR_KEY_SHIFT         (1)          /* Bits 7-1: Key Code */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_SYSTEM_H */
