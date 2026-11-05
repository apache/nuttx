/****************************************************************************
 * arch/x86_64/src/common/x86_64_switchcontext.c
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

#include <sched.h>
#include <assert.h>

#include <nuttx/debug.h>
#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>

#include <stdio.h>

#include "sched/sched.h"
#include "clock/clock.h"
#include "x86_64_internal.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void noinline_function x86_64_unlock(struct tcb_s *tcb)
{
  restore_critical_section(tcb, this_cpu());
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: x86_64_restore_unlocked
 *
 * Description:
 *   Restore the cpu lock and then the context of tcb, which has already
 *   been made the running task of this CPU.
 *
 *   Once the lock is restored, the task that this CPU still runs on can be
 *   resumed by another CPU, or its stack freed if it has exited, so that
 *   stack must not be used any more.  Restoring the lock takes a call (its
 *   return address and frame are on the stack) and, without optimization,
 *   tcb is reloaded from the stack afterwards.  So switch to this CPU's
 *   interrupt stack first.  It is free: this is not an interrupt handler
 *   and interrupts are disabled.
 *
 ****************************************************************************/

void x86_64_restore_unlocked(struct tcb_s *tcb)
{
  /* Top of this CPU's IRQ stack (IST1) */

  uintptr_t sp = (uintptr_t)g_isrstackalloc +
                 (this_cpu() + 1) * IRQ_STACK_SIZE;

  __asm__ volatile ("mov  %0, %%rsp\n\t"
                    "call *%%rax\n\t"
                    "mov  %%rbx, %%rdi\n\t"
                    "jmp  x86_64_fullcontextrestore"
                    :: "r" (sp), "a" (x86_64_unlock), "b" (tcb->xcp.regs),
                       "D" (tcb)
                    : "memory");
  __builtin_unreachable();
}

/****************************************************************************
 * Name: up_switch_context
 *
 * Description:
 *   A task is currently in the ready-to-run list but has been prepped
 *   to execute. Restore its context, and start execution.
 *
 * Input Parameters:
 *   tcb: Refers to the head task of the ready-to-run list
 *     which will be executed.
 *   rtcb: Refers to the running task which will be blocked.
 *
 ****************************************************************************/

void up_switch_context(struct tcb_s *tcb, struct tcb_s *rtcb)
{
#ifdef CONFIG_ARCH_KERNEL_STACK
  /* Update kernel stack top pointer */

  x86_64_set_ktopstk(tcb->xcp.kstkptr);
#endif

  /* Are we in an interrupt handler? */

  if (up_interrupt_context())
    {
      /* Restore addition x86_64 state */

      x86_64_restore_auxstate(tcb);
    }

  /* We are not in an interrupt handler.  Copy the user C context
   * into the TCB of the task that was previously active.  if
   * up_saveusercontext returns a non-zero value, then this is really the
   * previously running task restarting!
   */

  else if (!up_saveusercontext(rtcb->xcp.regs))
    {
      struct tcb_s **running_task;

      x86_64_restore_auxstate(tcb);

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

      running_task = &g_running_task;
      tcb = current_task(this_cpu());
      x86_64_switch_ugsbase(*running_task, tcb);
      nxsched_switch_context(*running_task, tcb);

      /* Record the new "running" task.  g_running_tasks[] is only used by
       * assertion logic for reporting crashes.
       */

      *running_task = tcb;

      /* Restore the cpu lock and switch to the new task */

      x86_64_restore_unlocked(tcb);
    }
}
