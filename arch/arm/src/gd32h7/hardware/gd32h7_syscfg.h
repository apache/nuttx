/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_syscfg.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SYSCFG_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SYSCFG_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include "hardware/gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SYSCFG.  The registers that exist only on one line are under
 * CONFIG_GD32H7_GD32H73X_75X or CONFIG_GD32H7_GD32H77X_78X
 * (gd32h73x_75x_syscfg.h V1.6.0, gd32h77x_78x_syscfg.h V0.6.0).
 */

/* Register addresses *******************************************************/

#define GD32H7_SYSCFG_PMCFG          (GD32H7_SYSCFG_BASE + 0x0004)
#define GD32H7_SYSCFG_EXTISS(n) \
          (GD32H7_SYSCFG_BASE + 0x0008 + ((n) << 2))
#define GD32H7_SYSCFG_LKCTL          (GD32H7_SYSCFG_BASE + 0x0018)
#define GD32H7_SYSCFG_CPSCTL         (GD32H7_SYSCFG_BASE + 0x0020)
#define GD32H7_SYSCFG_CPSCCCFG       (GD32H7_SYSCFG_BASE + 0x0028)
#define GD32H7_SYSCFG_CPUICAC        (GD32H7_SYSCFG_BASE + 0x0054)
#define GD32H7_SYSCFG_CPUDCAC        (GD32H7_SYSCFG_BASE + 0x0058)
#define GD32H7_SYSCFG_FPUINTEN       (GD32H7_SYSCFG_BASE + 0x005c)
#define GD32H7_SYSCFG_SRAMCFG0       (GD32H7_SYSCFG_BASE + 0x0064)
#define GD32H7_SYSCFG_USERCFG        (GD32H7_SYSCFG_BASE + 0x0300)

/* TIMERx configuration register 0 (slave and decoder modes).  The
 * quadrature decoder modes are set here, not in TIMERx_SMCFG.
 */

#define GD32H7_SYSCFG_TIMER0CFG0     (GD32H7_SYSCFG_BASE + 0x0100)
#define GD32H7_SYSCFG_TIMER1CFG0     (GD32H7_SYSCFG_BASE + 0x010c)
#define GD32H7_SYSCFG_TIMER2CFG0     (GD32H7_SYSCFG_BASE + 0x0118)
#define GD32H7_SYSCFG_TIMER3CFG0     (GD32H7_SYSCFG_BASE + 0x0124)
#define GD32H7_SYSCFG_TIMER4CFG0     (GD32H7_SYSCFG_BASE + 0x0130)
#define GD32H7_SYSCFG_TIMER7CFG0     (GD32H7_SYSCFG_BASE + 0x013c)
#define GD32H7_SYSCFG_TIMER22CFG0    (GD32H7_SYSCFG_BASE + 0x0154)
#define GD32H7_SYSCFG_TIMER23CFG0    (GD32H7_SYSCFG_BASE + 0x0160)
#define GD32H7_SYSCFG_TIMER30CFG0    (GD32H7_SYSCFG_BASE + 0x016c)
#define GD32H7_SYSCFG_TIMER31CFG0    (GD32H7_SYSCFG_BASE + 0x0178)

#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define GD32H7_SYSCFG_SRAMCFG1     (GD32H7_SYSCFG_BASE + 0x0068)
#endif

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_SYSCFG_BUSTO        (GD32H7_SYSCFG_BASE + 0x001c)
#  define GD32H7_SYSCFG_BUSTOSTAT    (GD32H7_SYSCFG_BASE + 0x0068)
#  define GD32H7_SYSCFG_PMCFG1       (GD32H7_SYSCFG_BASE + 0x0204)
#endif

/* Register bitfield definitions ********************************************/

/* EXTI source select (EXTISS0..3): 4 bits per EXTI line, four lines per
 * register.  The value is the GPIO port index of gd32h7_gpio.h.
 */

#define SYSCFG_EXTISS_REG(line)      ((line) >> 2)
#define SYSCFG_EXTISS_SHIFT(line)    (((line) & 3) << 2)
#define SYSCFG_EXTISS_MASK(line)     (15 << SYSCFG_EXTISS_SHIFT(line))

/* PMCFG: I2C fast mode plus and Ethernet PHY interface */

#define SYSCFG_PMCFG_I2C0FMPEN       (1 << 0)
#define SYSCFG_PMCFG_I2C1FMPEN       (1 << 1)
#define SYSCFG_PMCFG_I2C2FMPEN       (1 << 2)
#define SYSCFG_PMCFG_I2C3FMPEN       (1 << 3)
#define SYSCFG_PMCFG_ENET1_PHY_SEL   (1 << 22)  /* ENET1 RMII */
#define SYSCFG_PMCFG_ENET0_PHY_SEL   (1 << 23)  /* ENET0 RMII */

/* PMCFG and PMCFG1: protocol on the encoder pin groups of the EDIM
 * (GD32H77x/78x): IO_SEL_G0 in PMCFG for group 0, IO_SEL_G1 in PMCFG1 for
 * group 1.
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define SYSCFG_PMCFG_IO_SEL_G0_SHIFT  (28)     /* Bits 28-30: Group 0 */
#  define SYSCFG_PMCFG_IO_SEL_G0_MASK   (7 << SYSCFG_PMCFG_IO_SEL_G0_SHIFT)
#  define SYSCFG_PMCFG1_IO_SEL_G1_SHIFT (2)      /* Bits 2-4: Group 1 */
#  define SYSCFG_PMCFG1_IO_SEL_G1_MASK  (7 << SYSCFG_PMCFG1_IO_SEL_G1_SHIFT)
#  define SYSCFG_CODER_IO_AFMT          0
#  define SYSCFG_CODER_IO_TFMT          1
#  define SYSCFG_CODER_IO_ENDAT         2
#  define SYSCFG_CODER_IO_BISS          3
#  define SYSCFG_CODER_IO_NONE          4
#  define SYSCFG_CODER_IO_HDSL          5
#endif

/* SRAMCFG1: TCM wait state, needed above 350 MHz (GD32H73x/75x) */

#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define SYSCFG_SRAMCFG1_TCM_WAITSTATE (1 << 0)
#endif

/* USERCFG: effective boot mode and BOR threshold */

#define SYSCFG_USERCFG_BOR_TH_SHIFT  (0)
#define SYSCFG_USERCFG_BOR_TH_MASK   (3 << SYSCFG_USERCFG_BOR_TH_SHIFT)
#define SYSCFG_USERCFG_BOOT_SHIFT    (4)
#define SYSCFG_USERCFG_BOOT_MASK     (7 << SYSCFG_USERCFG_BOOT_SHIFT)

/* TIMERxCFG0: quadrature decoder modes.  Any non-zero value of a TSCFGn
 * field enables its mode; the TSCFG fields of the three TIMERxCFG
 * registers are mutually exclusive.
 */

#define SYSCFG_TIMERCFG0_TSCFG0_SHIFT (0)      /* Decoder mode 0: CI0 edges */
#define SYSCFG_TIMERCFG0_TSCFG0_MASK  (0x1f << SYSCFG_TIMERCFG0_TSCFG0_SHIFT)
#define SYSCFG_TIMERCFG0_TSCFG1_SHIFT (5)      /* Decoder mode 1: CI1 edges */
#define SYSCFG_TIMERCFG0_TSCFG1_MASK  (0x1f << SYSCFG_TIMERCFG0_TSCFG1_SHIFT)
#define SYSCFG_TIMERCFG0_TSCFG2_SHIFT (10)     /* Decoder mode 2: both */
#define SYSCFG_TIMERCFG0_TSCFG2_MASK  (0x1f << SYSCFG_TIMERCFG0_TSCFG2_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_SYSCFG_H */
