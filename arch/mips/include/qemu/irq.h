/****************************************************************************
 * arch/mips/include/qemu/irq.h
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

/* This file should never be included directly but, rather, only indirectly
 * through nuttx/irq.h
 */

#ifndef __ARCH_MIPS_INCLUDE_QEMU_IRQ_H
#define __ARCH_MIPS_INCLUDE_QEMU_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <arch/qemu/chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* In MIPS32 compatible interrupt mode each of the first eight NuttX IRQs
 * maps 1:1 to one of the CP0 Cause.IP pending bits.  IRQ 0/1 are the two
 * software interrupts (Cause.IP0/IP1); IRQ 2-7 are the six hardware
 * interrupt lines (Cause.IP2-IP7).  On QEMU Malta the ISA peripherals (the
 * 16550 UART included) are gathered behind a pair of cascaded i8259 PICs
 * whose output drives hardware line IP2 (QEMU_IRQ_HW0).
 */

#define QEMU_IRQ_SW0    0  /* Software interrupt 0 (Cause.IP0) */
#define QEMU_IRQ_SW1    1  /* Software interrupt 1 (Cause.IP1) */
#define QEMU_IRQ_HW0    2  /* Hardware interrupt 0 (Cause.IP2) */
#define QEMU_IRQ_HW1    3  /* Hardware interrupt 1 (Cause.IP3) */
#define QEMU_IRQ_HW2    4  /* Hardware interrupt 2 (Cause.IP4) */
#define QEMU_IRQ_HW3    5  /* Hardware interrupt 3 (Cause.IP5) */
#define QEMU_IRQ_HW4    6  /* Hardware interrupt 4 (Cause.IP6) */
#define QEMU_IRQ_HW5    7  /* Hardware interrupt 5 (Cause.IP7) */

/* The CP0 Count/Compare timer interrupt is wired to Cause.IP7 */

#define QEMU_IRQ_TIMER  QEMU_IRQ_HW5

/* The 16 ISA lines behind the cascaded i8259 occupy IRQ 8-23.  The i8259
 * cascade itself is wired to the CPU through IP2, so these are decoded by
 * polling the PICs when IP2 asserts.  COM1 (the console 16550) is on ISA
 * line 4.
 */

#define QEMU_IRQ_ISA_FIRST  8
#define QEMU_IRQ_COM1      (QEMU_IRQ_ISA_FIRST + 4)
#define QEMU_IRQ_ISA_LAST  (QEMU_IRQ_ISA_FIRST + 15)

/* The syscall exception, see CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION */

#define MIPS_IRQ_SYSCALL   (QEMU_IRQ_ISA_LAST + 1)

#define NR_IRQS            (MIPS_IRQ_SYSCALL + 1)  /* 25 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_MIPS_INCLUDE_QEMU_IRQ_H */
