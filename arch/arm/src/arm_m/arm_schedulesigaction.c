/****************************************************************************
 * arch/arm/src/arm_m/arm_schedulesigaction.c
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
#include <sched.h>
#include <assert.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <arch/arm_m/nvicpri.h>

#include "psr.h"
#include "exc_return.h"
#include "sched/sched.h"
#include "arm_internal.h"
#include "irq/irq.h"
#include "nvic.h"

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
  struct tcb_s *rtcb = running_task();
  uint32_t      ipsr = getipsr();

  if (tcb->xcp.saved_regs != NULL)
    {
      if ((tcb->flags & TCB_FLAG_SIGNAL_ACTION) == 0)
        {
          return;
        }

      /* SIGKILL ends the signal handler that runs: the thread never goes
       * back to the context that the handler interrupted.
       */

      tcb->xcp.saved_regs = NULL;
    }

  /* First, handle some special cases when the signal is
   * being delivered to the currently executing task.
   */

  if (tcb == rtcb && ipsr != NVIC_IRQ_PENDSV)
    {
      /* Context switch should be done in pendsv, for exception directly
       * last regs is not saved tcb->xcp.regs.
       */

      up_trigger_irq(NVIC_IRQ_PENDSV, 0);
    }
  else /* ipsr == NVIC_IRQ_PENDSV || tcb != rtcb */
    {
      /* Save the return PC, CPSR and either the BASEPRI or PRIMASK
       * registers (and perhaps also the LR).  These will be restored
       * by the signal trampoline after the signal has been delivered.
       */

      /* Save the current register context location */

      tcb->xcp.saved_regs           = tcb->xcp.regs;

      /* Stack pointer should be 8-byte aligned */

      tcb->xcp.regs                 = (void *)STACKFRAME_ALIGN_DOWN(
                                      (uint32_t)tcb->xcp.regs);

      /* Verify that duplicating the context frame will not underflow the
       * task stack.  The new frame is placed XCPTCONTEXT_SIZE below the
       * current one; if it drops below the stack allocation, the memcpy
       * below would write outside the stack.  Only check when the context
       * was saved on this task's stack: kernel and protected builds keep
       * the interrupt context on a separate interrupt stack.
       */

      if ((uint32_t)tcb->xcp.regs >= (uint32_t)tcb->stack_alloc_ptr &&
          (uint32_t)tcb->xcp.regs <
          (uint32_t)tcb->stack_alloc_ptr + tcb->adj_stack_size &&
          (uint32_t)tcb->xcp.regs - XCPTCONTEXT_SIZE <
          (uint32_t)tcb->stack_alloc_ptr)
        {
          PANIC();
        }

      /* Duplicate the register context.  These will be
       * restored by the signal trampoline after the signal has been
       * delivered.
       */

      tcb->xcp.regs                 = (void *)
                                      ((uint32_t)tcb->xcp.regs -
                                                 XCPTCONTEXT_SIZE);
      memcpy(tcb->xcp.regs, tcb->xcp.saved_regs, XCPTCONTEXT_SIZE);

      tcb->xcp.regs[REG_SP]         = (uint32_t)tcb->xcp.regs +
                                                XCPTCONTEXT_SIZE;

      /* Then set up to vector to the trampoline with interrupts
       * disabled.  We must already be in privileged thread mode to be
       * here.
       */

      tcb->xcp.regs[REG_PC]         = (uint32_t)arm_sigdeliver;
#ifdef CONFIG_ARCH_ARMV6M
      tcb->xcp.regs[REG_PRIMASK]    = 1;
#else
      tcb->xcp.regs[REG_BASEPRI]    = NVIC_SYSH_DISABLE_PRIORITY;
#endif
      tcb->xcp.regs[REG_XPSR]       = ARM_XPSR_T;
#ifdef CONFIG_BUILD_PROTECTED
      tcb->xcp.regs[REG_LR]         = EXC_RETURN_THREAD;
      tcb->xcp.regs[REG_EXC_RETURN] = EXC_RETURN_THREAD;
      tcb->xcp.regs[REG_CONTROL]    = (getcontrol() & ~CONTROL_NPRIV) |
                                       CONTROL_PACBTI_MASK;
      tcb->xcp.regs[REG_CONTROL]    = getcontrol() & ~CONTROL_NPRIV;
#else
      tcb->xcp.regs[REG_LR]         = 0; /* Avoid backtracing back. */
#endif
    }
}
