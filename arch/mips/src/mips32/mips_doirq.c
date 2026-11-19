/****************************************************************************
 * arch/mips/src/mips32/mips_doirq.c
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

#include <stdbool.h>
#include <stdint.h>
#include <assert.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <arch/board/board.h>
#include <arch/mips32/cp0.h>
#include <sched/sched.h>

#include "mips_internal.h"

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
 * Name: mips_doirq
 *
 * Description:
 *   Called from the assembly interrupt vector of every MIPS32 chip with the
 *   register context saved on the interrupted stack.  The chip-specific
 *   mips_decodeirq() finds and dispatches the pending interrupts; this
 *   function does the bookkeeping around it that is the same on every chip.
 *
 *   With CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION, the chip also calls it for
 *   the syscall exception, which is dispatched as MIPS_IRQ_SYSCALL.
 *
 * Returned Value:
 *   The register context to restore.  It differs from regs if a context
 *   switch occurred while the interrupts were being dispatched.
 *
 ****************************************************************************/

uint32_t *mips_doirq(uint32_t *regs)
{
  struct tcb_s **running_task = &g_running_tasks[this_cpu()];
#ifdef CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION
  uint32_t cause = cp0_getcause();
  bool syscall = (cause & CP0_CAUSE_EXCCODE_MASK) == CP0_CAUSE_EXCCODE_SYS;

  if (syscall)
    {
      /* Return past the syscall instruction.  NuttX never issues it in a
       * branch delay slot, where EPC would point to the branch instead.
       * This must precede saving the context below, or a task switched
       * out by the system call would resume at the syscall instruction and
       * issue it again.
       */

      DEBUGASSERT((cause & CP0_CAUSE_BD) == 0);
      regs[REG_EPC] += 4;
    }
#endif

  /* Keep the interrupted context in the TCB of the task that was running,
   * where the common code expects the "running regs".
   */

  if (*running_task != NULL)
    {
      mips_copystate((*running_task)->xcp.regs, regs);
    }

  board_autoled_on(LED_INIRQ);

  /* Current regs non-zero indicates that we are processing an interrupt;
   * it is also used to manage interrupt level context switches.  Nested
   * interrupts are not supported.
   */

  DEBUGASSERT(up_current_regs() == NULL);
  up_set_current_regs(regs);

#ifdef CONFIG_MIPS32_USE_SYSCALL_INSTRUCTION
  if (syscall)
    {
      irq_dispatch(MIPS_IRQ_SYSCALL, regs);
    }
  else
    {
      mips_decodeirq(regs);
    }
#else
  mips_decodeirq(regs);
#endif

  /* If an interrupt level context switch occurred, update the scheduler
   * parameters.
   */

  if (regs != up_current_regs())
    {
      nxsched_switch_context(*running_task, this_task());
    }

  /* If a context switch occurred while processing the interrupt then
   * the current regs may have changed.  Returning a value different from
   * the input regs tells the lower level that a context switch occurred.
   */

  regs = up_current_regs();

  /* Record the task that will run when the interrupt returns.  Its state
   * is saved to its TCB on the next interrupt entry (see above).
   */

  *running_task = this_task();

  up_set_current_regs(NULL);
  board_autoled_off(LED_INIRQ);

  return regs;
}
