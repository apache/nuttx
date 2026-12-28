/****************************************************************************
 * arch/arm/src/ra6m3/hardware/ra_icu.h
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

#ifndef __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_ICU_H
#define __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_ICU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/ra_memorymap.h"

#if defined(CONFIG_RA6M3_FAMILY)
#  include "hardware/ra6m3_icu.h"
#else
#  error "Unsupported RA memory map"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define R_ICU_IRQCR_OFFSET                0x0000  /* IRQ Control Register (8-bits) */
#define R_ICU_NMISR_OFFSET                0x0140  /* Non-Maskable Interrupt Status Register (16-bits) */
#define R_ICU_NMIER_OFFSET                0x0120  /* Non-Maskable Interrupt Enable Register (16-bits) */
#define R_ICU_NMICLR_OFFSET               0x0130  /* Non-Maskable Interrupt Status Clear Register (16-bits) */
#define R_ICU_NMICR_OFFSET                0x0100  /* NMI Pin Interrupt Control Register (8-bits) */
#define R_ICU_IELSR_OFFSET                0x0300  /* ICU Event Link Setting Register (32-bits) */
#define R_ICU_DELSR_OFFSET                0x0280  /* DMAC Event Link Setting Register (32-bits) */
#define R_ICU_SELSR0_OFFSET               0x0200  /* SYS Event Link Setting Register (16-bits) */
#define R_ICU_WUPEN_OFFSET                0x01a0  /* Wake Up Interrupt Enable Register (32-bits) */

/* Register Addresses *******************************************************/

#define R_ICU_IRQCR(p)                    (R_ICU_BASE + R_ICU_IRQCR_OFFSET + (p)*0x0001)
#define R_ICU_NMISR                       (R_ICU_BASE + R_ICU_NMISR_OFFSET)
#define R_ICU_NMIER                       (R_ICU_BASE + R_ICU_NMIER_OFFSET)
#define R_ICU_NMICLR                      (R_ICU_BASE + R_ICU_NMICLR_OFFSET)
#define R_ICU_NMICR                       (R_ICU_BASE + R_ICU_NMICR_OFFSET)
#define R_ICU_IELSR(p)                    (R_ICU_BASE + R_ICU_IELSR_OFFSET + (p)*0x0004)
#define R_ICU_DELSR(p)                    (R_ICU_BASE + R_ICU_DELSR_OFFSET + (p)*0x0004)
#define R_ICU_SELSR0                      (R_ICU_BASE + R_ICU_SELSR0_OFFSET)
#define R_ICU_WUPEN                       (R_ICU_BASE + R_ICU_WUPEN_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* IRQ Control Register (8-bits) */

#define R_ICU_IRQCR_FLTEN                 (1 <<  7) /* 80: IRQ Digital Filter Enable */
#define R_ICU_IRQCR_FCLKSEL_SHIFT         (4)       /* 10: IRQ Digital Filter Sampling Clock Select */
#define R_ICU_IRQCR_FCLKSEL_MASK          (0x03)
#define R_ICU_IRQCR_IRQMD                 (0)       /* 01: IRQ Detection Sense Select */
#define R_ICU_IRQCR_IRQMD_MASK            (0x03)

/* NMI Pin Interrupt Control Register (8-bits) */

#define R_ICU_NMICR_NFLTEN                (1 <<  7) /* 80: NMI Digital Filter Enable */
#define R_ICU_NMICR_NFCLKSEL_SHIFT        (4)       /* 10: NMI Digital Filter Sampling Clock Select */
#define R_ICU_NMICR_NFCLKSEL_MASK         (0x03)
#define R_ICU_NMICR_NMIMD                 (1 <<  0) /* 01: NMI Detection Set */

/* ICU Event Link Setting Register (32-bits) */

#define R_ICU_IELSR_DTCE                  (1 << 24) /* 1000000: DTC Activation Enable */
#define R_ICU_IELSR_IR                    (1 << 16) /* 10000: Interrupt Status Flag */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Functions Prototypes
 ****************************************************************************/

#endif /* __ARCH_ARM_SRC_RA6M3_HARDWARE_RA_ICU_H */
