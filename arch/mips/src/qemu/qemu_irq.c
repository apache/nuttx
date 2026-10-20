/****************************************************************************
 * arch/mips/src/qemu/qemu_irq.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include <arch/irq.h>
#include <arch/mips32/cp0.h>

#include "mips_internal.h"
#include "qemu_i8259.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_irqinitialize
 ****************************************************************************/

void up_irqinitialize(void)
{
  uint32_t regval;

  /* Mask every interrupt line while the vectors are being wired up */

  regval  = cp0_getstatus();
  regval &= ~CP0_STATUS_IM_MASK;
  cp0_putstatus(regval);

  /* The syscall exception drives the context switches */

  irq_attach(MIPS_IRQ_SYSCALL, mips_swint0, NULL);

  /* Bring the cascaded i8259 PICs up with every ISA line masked.  The ISA
   * sources (the 16550 console included) are unmasked at the PIC by
   * up_enable_irq().
   */

  qemu_i8259_initialize();

  /* The timer handler is attached later, by up_timer_initialize().  Move
   * the Compare match a full Count period away so that the timer cannot
   * interrupt before then; writing Compare also clears a timer interrupt
   * left pending since reset.
   */

  cp0_putcompare(cp0_getcount() - 1);

  /* Enable interrupts.  The interrupt lines stay open in Status.IM, the
   * mask that up_initial_state() also gives every new task; the sources are
   * masked at their controllers instead (see up_disable_irq()).
   */

  regval = cp0_getstatus();
#ifndef CONFIG_SUPPRESS_INTERRUPTS
  regval |= CP0_STATUS_INT_ENALL;
#endif
  regval |= CP0_STATUS_IE;
  cp0_putstatus(regval);
}

/****************************************************************************
 * Name: up_disable_irq
 *
 * Description:
 *   Disable the ISA interrupt at the i8259.  The CPU interrupt lines
 *   (QEMU_IRQ_SW0 to QEMU_IRQ_HW5) are not masked here: Status.IM is the
 *   mask up_irq_save() and up_irq_restore() use for critical sections, so
 *   an IM change made inside one, as irq_attach() does, is undone when it
 *   ends.  Those lines are controlled at their sources instead: the
 *   software interrupts are not used, the ISA sources behind IP2 are masked
 *   at the i8259, and the timer on IP7 is driven through Compare.
 *
 ****************************************************************************/

void up_disable_irq(int irq)
{
  irqstate_t flags;

  if (irq >= QEMU_IRQ_ISA_FIRST && irq <= QEMU_IRQ_ISA_LAST)
    {
      flags = up_irq_save();
      qemu_i8259_disable(irq - QEMU_IRQ_ISA_FIRST);
      up_irq_restore(flags);
    }
}

/****************************************************************************
 * Name: up_enable_irq
 *
 * Description:
 *   Enable the ISA interrupt at the i8259.  The CPU interrupt lines are
 *   always open (see up_disable_irq()).
 *
 ****************************************************************************/

void up_enable_irq(int irq)
{
  irqstate_t flags;

  if (irq >= QEMU_IRQ_ISA_FIRST && irq <= QEMU_IRQ_ISA_LAST)
    {
      flags = up_irq_save();
      qemu_i8259_enable(irq - QEMU_IRQ_ISA_FIRST);
      up_irq_restore(flags);
    }
}
