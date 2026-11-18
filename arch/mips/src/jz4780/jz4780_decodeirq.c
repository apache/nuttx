/****************************************************************************
 * arch/mips/src/jz4780/jz4780_decodeirq.c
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

#include <debug.h>

#include <stdint.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <arch/board/board.h>

#include "mips_internal.h"
#include "jz4780_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mips_decodeirq
 *
 * Description:
 *   Called from mips_doirq() when an interrupt exception occurs.  This
 *   function decodes and dispatches the pending interrupts.
 *
 ****************************************************************************/

void mips_decodeirq(uint32_t *regs)
{
  unsigned int source = getreg32(ICPR0);
  unsigned int source1 = getreg32(ICPR1);

  int irq = -1;

  if (source != 0)
    {
      irq = 31 - __builtin_clz(source);
    }
  else if (source1 != 0)
    {
      irq = 32 + 31 - __builtin_clz(source1);
    }

  if (irq == JZ4780_IRQ_TCU1)
    {
      putreg32(TFCR_FFCL5, TFCR);
    }
  else if (irq == JZ4780_IRQ_TCU2)
    {
      uint32_t tfcr = getreg32(TFR) & 0xdf;

      if (!tfcr)
        {
          irq = -1;
        }
      else
        {
          int n = 31 - __builtin_clz(tfcr);

          putreg32(TFCR_FFCL(n), TFCR);
          irq = IRQ_TMR0 + n;
        }
    }
  else if (irq == JZ4780_IRQ_GPIOE)
    {
#ifdef CONFIG_ARCH_BOARD_CI20

      /* Ack the ethernet interrupt */

      putreg32(BOARD_ETH_FLG, JZ4780_BASE_GPIOE + GPIO_FLGC);
#endif
    }

  if (irq >= 0)
    {
      /* Deliver the IRQ */

      irq_dispatch(irq, regs);
    }
}

/****************************************************************************
 * Name: jz4780_swint0
 *
 * Description:
 *   Called from assembly language logic when an interrupt exception occurs.
 *   Software interrupts are unused on this platform
 *
 ****************************************************************************/

uint32_t *jz4780_swint0(uint32_t *regs)
{
  /* Leave this here so we can test exception handler placement */

  _alert("Unexpected software interrupt\n");
  return regs;
}

