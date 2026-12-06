/****************************************************************************
 * arch/arm/src/arm_a_r/arm_schedulesigaction.c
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

#include "arm.h"
#include "sched/sched.h"
#include "arm_internal.h"
#include "irq/irq.h"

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
  sinfo("tcb=%p, rtcb=%p current_regs=%p\n", tcb, this_task(),
        this_task()->xcp.regs);

  /* Save the return lr and cpsr and one scratch register.  These
   * will be restored by the signal trampoline after the signals
   * have been delivered.
   */

  /* Save the current register context location */

  tcb->xcp.saved_regs      = tcb->xcp.regs;

#ifdef CONFIG_ARCH_KERNEL_STACK
  /* An interrupt in user mode saves the context on the user stack.  That
   * stack may not be mapped now (a kill() from another process), so build
   * the trampoline context on the top of the kernel stack.  It is not in
   * use while the thread runs user code.
   */

  if (tcb->xcp.kstack != NULL &&
      (tcb->xcp.regs < tcb->xcp.kstack ||
       tcb->xcp.regs >= tcb->xcp.kstack + ARCH_KERNEL_STACKSIZE / 4))
    {
      tcb->xcp.regs        = tcb->xcp.kstack + ARCH_KERNEL_STACKSIZE / 4 -
                             XCPTCONTEXT_REGS;
      memset(tcb->xcp.regs, 0, XCPTCONTEXT_SIZE);
    }
  else
#endif
    {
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

      tcb->xcp.regs            = (void *)
                                 ((uint32_t)tcb->xcp.regs -
                                            XCPTCONTEXT_SIZE);
      memcpy(tcb->xcp.regs, tcb->xcp.saved_regs, XCPTCONTEXT_SIZE);
    }

  tcb->xcp.regs[REG_SP]    = (uint32_t)tcb->xcp.regs +
                                       XCPTCONTEXT_SIZE;

  /* Then set up to vector to the trampoline with interrupts
   * disabled
   */

  tcb->xcp.regs[REG_LR]    = 0; /* Avoid backtracing back. */
  tcb->xcp.regs[REG_PC]    = (uint32_t)arm_sigdeliver;
  tcb->xcp.regs[REG_CPSR]  = (PSR_MODE_SYS | PSR_I_BIT | PSR_F_BIT);
#ifdef CONFIG_ARM_THUMB
  tcb->xcp.regs[REG_CPSR] |= PSR_T_BIT;
#endif
}
