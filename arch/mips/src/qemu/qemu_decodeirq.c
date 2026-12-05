/****************************************************************************
 * arch/mips/src/qemu/qemu_decodeirq.c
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
#include <arch/mips32/cp0.h>

#include "mips_internal.h"
#include "qemu_i8259.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mips_decodeirq
 *
 * Description:
 *   Called from mips_doirq() when an interrupt (Cause.ExcCode == 0)
 *   occurs.  Decodes the pending, unmasked CP0 interrupt lines and
 *   dispatches each.  Unlike the PIC32 EIC, the pending source comes
 *   straight from Cause.IP[7:0] masked by Status.IM[7:0] (the two fields
 *   are bit-aligned), so each NuttX IRQ equals its IP bit index.
 *
 ****************************************************************************/

void mips_decodeirq(uint32_t *regs)
{
  uint32_t pending;
  int irq;

  /* Pending AND unmasked interrupt lines live in Cause.IP & Status.IM,
   * which overlap at bits 8-15.
   */

  pending = (cp0_getcause() & cp0_getstatus() & CP0_STATUS_IM_MASK)
            >> CP0_STATUS_IM_SHIFT;

  for (irq = 0; pending != 0; irq++, pending >>= 1)
    {
      if ((pending & 1) == 0)
        {
          continue;
        }

      if (irq == QEMU_IRQ_HW0)
        {
          /* IP2 is the i8259 cascade.  Poll the PICs to find the ISA
           * source, dispatch it as its NuttX IRQ, then signal
           * end-of-interrupt so the PIC can reassert on the next edge.  A
           * spurious assert (poll returns -1) still needs a master EOI.
           */

          int isairq = qemu_i8259_poll();

          if (isairq >= 0)
            {
              irq_dispatch(QEMU_IRQ_ISA_FIRST + isairq, regs);
              qemu_i8259_eoi(isairq);
            }
          else
            {
              qemu_i8259_eoi(0);
            }
        }
      else
        {
          irq_dispatch(irq, regs);
        }
    }
}
