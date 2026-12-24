/****************************************************************************
 * arch/xtensa/src/common/xtensa_irqdispatch.c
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
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/board.h>
#include <arch/board/board.h>
#include <arch/chip/core-isa.h>

#include "chip.h"
#include "xtensa.h"

#include "sched/sched.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* From user mode, only two reserved system calls are allowed: setjmp() uses
 * SYS_flush_context to spill the register windows, and a signal handler that
 * the kernel dispatched uses SYS_signal_handler_return to return.
 */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
#  define USER_SIGRETURN(tcb, cmd) \
     ((cmd) == SYS_signal_handler_return && (tcb)->xcp.sigreturn != 0)
#else
#  define USER_SIGRETURN(tcb, cmd) false
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

uint32_t *xtensa_irq_dispatch(int irq, uint32_t *regs)
{
  struct tcb_s **running_task = &g_running_task;
  struct tcb_s *tcb;

#ifndef CONFIG_BUILD_FLAT
  if (irq == XTENSA_IRQ_SYSCALL && xtensa_isuser(regs) &&
      regs[REG_A2] < CONFIG_SYS_RESERVED &&
      regs[REG_A2] != SYS_flush_context &&
      !USER_SIGRETURN(*running_task, regs[REG_A2]))
    {
      regs[REG_A2] = -ENOSYS;
      return regs;
    }
#endif

#ifdef CONFIG_SUPPRESS_INTERRUPTS
  board_autoled_on(LED_INIRQ);
  PANIC();

#else

  board_autoled_on(LED_INIRQ);

  /* Nested interrupts are not supported */

  DEBUGASSERT(!up_interrupt_context());

  /* Set irq flag */

  up_set_interrupt_context(true);

  /* This judgment proves that (*running_task)->xcp.regs
   * is invalid, and we can safely overwrite it.
   */

  if (!(XTENSA_IRQ_SYSCALL == irq && regs[REG_A2] == SYS_restore_context))
    {
      (*running_task)->xcp.regs = regs;
    }

  /* Deliver the IRQ */

  irq_dispatch(irq, regs);
  tcb = this_task();

  /* Check for a context switch.  If a context switch occurred, then
   * current_regs will have a different value than it did on entry.
   */

  if (*running_task != tcb)
    {
#ifdef CONFIG_ARCH_KERNEL_STACK
      /* An interrupt can stop user code.  Move the registers to the kernel
       * stack while the address environment of that thread is selected.
       */

      if (irq != XTENSA_IRQ_SYSCALL)
        {
          xtensa_kstack_saveregs(*running_task);
        }
#endif

#ifdef CONFIG_ARCH_ADDRENV
      /* Make sure that the address environment for the previously
       * running task is closed down gracefully (data caches dump,
       * MMU flushed) and set up the address environment for the new
       * thread at the head of the ready-to-run list.
       */

      addrenv_switch(tcb);
      tcb = this_task();
#endif

      /* Update scheduler parameters */

      nxsched_switch_context(*running_task, tcb);

      /* Record the new "running" task when context switch occurred.
       * g_running_tasks[] is only used by assertion logic for reporting
       * crashes.
       */

      *running_task = tcb;
    }

  /* Set irq flag */

  up_set_interrupt_context(false);
#endif

  board_autoled_off(LED_INIRQ);

  regs = tcb->xcp.regs;

  /* (*running_task)->xcp.regs is about to become invalid
   * and will be marked as NULL to avoid misusage.
   */

  (*running_task)->xcp.regs = NULL;
  return regs;
}
