/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_rcu.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RCU_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RCU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#if defined(CONFIG_GD32H7_GD32H73X_75X)
#  include "hardware/gd32h73x_75x_rcu.h"
#elif defined(CONFIG_GD32H7_GD32H77X_78X)
#  include "hardware/gd32h77x_78x_rcu.h"
#else
#  error "Unknown GD32H7 line"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Field values shared by both lines */

/* CFG0: system clock source (SCS) and its status (SCSS) */

#define RCU_CFG0_SCS_IRC64MDIV          (0 << RCU_CFG0_SCS_SHIFT)
#define RCU_CFG0_SCS_HXTAL              (1 << RCU_CFG0_SCS_SHIFT)
#define RCU_CFG0_SCS_LPIRC4M            (2 << RCU_CFG0_SCS_SHIFT)
#define RCU_CFG0_SCS_PLL0P              (3 << RCU_CFG0_SCS_SHIFT)

#define RCU_CFG0_SCSS_IRC64MDIV         (0 << RCU_CFG0_SCSS_SHIFT)
#define RCU_CFG0_SCSS_HXTAL             (1 << RCU_CFG0_SCSS_SHIFT)
#define RCU_CFG0_SCSS_LPIRC4M           (2 << RCU_CFG0_SCSS_SHIFT)
#define RCU_CFG0_SCSS_PLL0P             (3 << RCU_CFG0_SCSS_SHIFT)

/* CFG0: AHB prescaler.  There is no /32. */

#define RCU_CFG0_AHBPSC_DIV1            (0 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV2            (8 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV4            (9 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV8            (10 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV16           (11 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV64           (12 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV128          (13 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV256          (14 << RCU_CFG0_AHBPSC_SHIFT)
#define RCU_CFG0_AHBPSC_DIV512          (15 << RCU_CFG0_AHBPSC_SHIFT)

/* CFG0: APB1..4 prescalers, all with the same encoding.  Shift the value
 * with RCU_CFG0_APBxPSC_SHIFT.
 */

#define RCU_APBPSC_DIV1                 0
#define RCU_APBPSC_DIV2                 4
#define RCU_APBPSC_DIV4                 5
#define RCU_APBPSC_DIV8                 6
#define RCU_APBPSC_DIV16                7

/* PLLALL: clock source of PLL0..2, PLL0 input range and VCO */

#define RCU_PLLALL_PLLSEL_IRC64MDIV     (0 << RCU_PLLALL_PLLSEL_SHIFT)
#define RCU_PLLALL_PLLSEL_LPIRC4M       (1 << RCU_PLLALL_PLLSEL_SHIFT)
#define RCU_PLLALL_PLLSEL_HXTAL         (2 << RCU_PLLALL_PLLSEL_SHIFT)

#define RCU_PLLALL_PLL0RNG_1M_2M        (0 << RCU_PLLALL_PLL0RNG_SHIFT)
#define RCU_PLLALL_PLL0RNG_2M_4M        (1 << RCU_PLLALL_PLL0RNG_SHIFT)
#define RCU_PLLALL_PLL0RNG_4M_8M        (2 << RCU_PLLALL_PLL0RNG_SHIFT)
#define RCU_PLLALL_PLL0RNG_8M_16M       (3 << RCU_PLLALL_PLL0RNG_SHIFT)

#define RCU_PLLALL_PLL1RNG_1M_2M        (0 << RCU_PLLALL_PLL1RNG_SHIFT)
#define RCU_PLLALL_PLL1RNG_2M_4M        (1 << RCU_PLLALL_PLL1RNG_SHIFT)
#define RCU_PLLALL_PLL1RNG_4M_8M        (2 << RCU_PLLALL_PLL1RNG_SHIFT)
#define RCU_PLLALL_PLL1RNG_8M_16M       (3 << RCU_PLLALL_PLL1RNG_SHIFT)

#define RCU_PLLALL_PLL2RNG_1M_2M        (0 << RCU_PLLALL_PLL2RNG_SHIFT)
#define RCU_PLLALL_PLL2RNG_2M_4M        (1 << RCU_PLLALL_PLL2RNG_SHIFT)
#define RCU_PLLALL_PLL2RNG_4M_8M        (2 << RCU_PLLALL_PLL2RNG_SHIFT)
#define RCU_PLLALL_PLL2RNG_8M_16M       (3 << RCU_PLLALL_PLL2RNG_SHIFT)

/* RCU_PLLALL_PLLnVCOSEL clear: wide VCO, 192 to 836 MHz.
 * RCU_PLLALL_PLLnVCOSEL set:   narrow VCO, 150 to 420 MHz.
 */

/* CFG1/CFG4/CFG5: kernel clock of the USARTs */

#define RCU_USARTSEL_APB                0
#define RCU_USARTSEL_AHB                1
#define RCU_USARTSEL_LXTAL              2
#define RCU_USARTSEL_IRC64MDIV          3

/* ADDCTL1: IRC64M divider (CK_IRC64MDIV) */

#define RCU_ADDCTL1_IRC64MDIV_DIV1      (0 << RCU_ADDCTL1_IRC64MDIV_SHIFT)
#define RCU_ADDCTL1_IRC64MDIV_DIV2      (1 << RCU_ADDCTL1_IRC64MDIV_SHIFT)
#define RCU_ADDCTL1_IRC64MDIV_DIV4      (2 << RCU_ADDCTL1_IRC64MDIV_SHIFT)
#define RCU_ADDCTL1_IRC64MDIV_DIV8      (3 << RCU_ADDCTL1_IRC64MDIV_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RCU_H */
