/****************************************************************************
 * arch/risc-v/src/common/riscv_schedulesigaction.c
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

#include <inttypes.h>
#include <stdint.h>
#include <sched.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/arch.h>
#include <nuttx/spinlock.h>

#include "sched/sched.h"
#include "riscv_internal.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_schedule_sigaction
 *
 * Description:
 *   This function is called by the OS when one or more
 *   signal handling actions have been queued for execution.
 *   The architecture specific code must configure things so
 *   that the 'sigdeliver' callback is executed on the thread
 *   specified by 'tcb' as soon as possible.
 *
 *   This function may be called from interrupt handling logic.
 *
 *   This operation should not cause the task to be unblocked
 *   nor should it cause any immediate execution of sigdeliver.
 *   Typically, a few cases need to be considered:
 *
 *   (1) This function may be called from an interrupt handler
 *       During interrupt processing, all xcptcontext structures
 *       should be valid for all tasks.  That structure should
 *       be modified to invoke sigdeliver() either on return
 *       from (this) interrupt or on some subsequent context
 *       switch to the recipient task.
 *   (2) If not in an interrupt handler and the tcb is NOT
 *       the currently executing task, then again just modify
 *       the saved xcptcontext structure for the recipient
 *       task so it will invoke sigdeliver when that task is
 *       later resumed.
 *   (3) If not in an interrupt handler and the tcb IS the
 *       currently executing task -- just call the signal
 *       handler now.
 *
 * Assumptions:
 *   Called from critical section
 *
 ****************************************************************************/

void up_schedule_sigaction(struct tcb_s *tcb)
{
  uintptr_t int_ctx;

  sinfo("tcb=%p, rtcb=%p current_regs=%p\n", tcb, this_task(),
        this_task()->xcp.regs);

  /* Save the return EPC and STATUS registers.  These will be
   * by the signal trampoline after the signal has been delivered.
   */

  /* Save the current register context location */

  tcb->xcp.saved_regs        = tcb->xcp.regs;

  /* If the signal is targeted at the task that is currently running, its
   * extended (FPU / vector) registers are still live in hardware:  the
   * trap entry logic saves the integer registers only.  Flush them into
   * the TCB save area now, before the context frame is duplicated below,
   * so that:
   *
   *   1. The state that riscv_sigdeliver() restores on return holds the
   *      interrupted FPU / vector context, which the signal handler is
   *      free to clobber.
   *   2. When the FPU registers share the frame with the integer ones
   *      (CONFIG_ARCH_LAZYFPU disabled, so XCPTCONTEXT_SIZE covers both),
   *      the memcpy() below duplicates a valid FPU snapshot.
   *
   * Any other task had its extended state flushed when it was switched
   * out, so there is nothing to do in that case.
   */

  if (tcb == this_task())
    {
      riscv_savecontext(tcb);
    }

  /* Verify that duplicating the context frame will not underflow the
   * task stack.  The new frame is placed XCPTCONTEXT_SIZE below the
   * current one; if it drops below the stack allocation, the memcpy
   * below would write outside the stack.  Only check when the context
   * was saved on this task's stack: kernel and protected builds keep
   * the interrupt context on a separate interrupt stack.
   */

  if ((uintptr_t)tcb->xcp.regs >= (uintptr_t)tcb->stack_alloc_ptr &&
      (uintptr_t)tcb->xcp.regs <
      (uintptr_t)tcb->stack_alloc_ptr + tcb->adj_stack_size &&
      (uintptr_t)tcb->xcp.regs - XCPTCONTEXT_SIZE <
      (uintptr_t)tcb->stack_alloc_ptr)
    {
      PANIC();
    }

  /* Duplicate the register context.  These will be
   * restored by the signal trampoline after the signal has been
   * delivered.
   */

  tcb->xcp.regs              = (uintreg_t *)
                               ((uintptr_t)tcb->xcp.regs -
                                           XCPTCONTEXT_SIZE);

  memcpy(tcb->xcp.regs, tcb->xcp.saved_regs, XCPTCONTEXT_SIZE);

  tcb->xcp.regs[REG_SP]      = (uintptr_t)tcb->xcp.regs +
                                              XCPTCONTEXT_SIZE;

  /* Then set up to vector to the trampoline with interrupts
   * disabled.  We must already be in privileged thread mode to be
   * here.
   */

  tcb->xcp.regs[REG_EPC]     = (uintptr_t)riscv_sigdeliver;

  int_ctx                    = tcb->xcp.regs[REG_INT_CTX];
  int_ctx                   &= ~STATUS_PIE;
#ifndef CONFIG_BUILD_FLAT
  int_ctx                   |= STATUS_PPP;
#endif

  tcb->xcp.regs[REG_INT_CTX] = int_ctx;
}
