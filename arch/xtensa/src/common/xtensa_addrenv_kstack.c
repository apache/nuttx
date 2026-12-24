/****************************************************************************
 * arch/xtensa/src/common/xtensa_addrenv_kstack.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>

#include "xtensa.h"

#if defined(CONFIG_ARCH_ADDRENV) && defined(CONFIG_ARCH_KERNEL_STACK)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_addrenv_kstackalloc
 *
 * Description:
 *   This function is called when a new thread is created to allocate the
 *   new thread's kernel stack.  This function may be called for certain
 *   terminating threads which have no kernel stack.  It must be tolerant of
 *   that case.
 *
 *   The stack comes from the kernel heap, which lives in internal SRAM and
 *   is mapped identically no matter which address environment is selected.
 *   That is the whole point of it:  the kernel needs somewhere to keep the
 *   exception frame and its spilled register windows that does not move when
 *   up_addrenv_select() reprograms the user cache-MMU windows.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread that requires the kernel stack.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_kstackalloc(struct tcb_s *tcb)
{
  DEBUGASSERT(tcb && tcb->xcp.kstack == NULL);

  tcb->xcp.kstack = kmm_memalign(STACKFRAME_ALIGN, ARCH_KERNEL_STACKSIZE);
  if (tcb->xcp.kstack == NULL)
    {
      berr("ERROR: Failed to allocate the kernel stack\n");
      return -ENOMEM;
    }

  /* Xtensa stacks grow down and must stay aligned, so the usable top is the
   * far end of the allocation.
   */

  tcb->xcp.ktopstk = (uint32_t *)STACKFRAME_ALIGN_DOWN(
    (uintptr_t)tcb->xcp.kstack + ARCH_KERNEL_STACKSIZE);

  return OK;
}

/****************************************************************************
 * Name: up_addrenv_kstackfree
 *
 * Description:
 *   This function is called when any thread exits.  This function frees
 *   the kernel stack.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread that no longer requires the kernel stack.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int up_addrenv_kstackfree(struct tcb_s *tcb)
{
  DEBUGASSERT(tcb);

  /* Does the exiting thread have a kernel stack? */

  if (tcb->xcp.kstack != NULL)
    {
      kmm_free(tcb->xcp.kstack);
      tcb->xcp.kstack  = NULL;
      tcb->xcp.ktopstk = NULL;
    }

  return OK;
}

/****************************************************************************
 * Name: xtensa_kstack_saveregs
 *
 * Description:
 *   Move the saved registers of a thread to its kernel stack.
 *
 *   An exception in user code leaves the registers on the user stack.  They
 *   must not stay there when the thread does not resume at once:  only the
 *   address environment of the thread can reach them, and a signal handler
 *   runs on the same user stack.
 *
 *   Nothing else is on the kernel stack while user code runs, except for the
 *   signal dispatch below which a signal handler runs.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread.  xcp.regs is its saved registers and its
 *         address environment is the selected one.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void xtensa_kstack_saveregs(struct tcb_s *tcb)
{
  struct xcptcontext *xcp = &tcb->xcp;
  uint32_t *regs;

  if (xcp->kstack == NULL ||
      (xcp->regs >= xcp->kstack && xcp->regs < xcp->ktopstk))
    {
      return;
    }

  regs = (xcp->kstkptr != NULL ? xcp->kstkptr : xcp->ktopstk) -
         XCPTCONTEXT_REGS;

  /* The reserved words at the end are not registers.  Below a signal
   * dispatch they are the base save area of its stack frame.
   */

  memcpy(regs, xcp->regs, XCPTCONTEXT_SIZE - RESERVE_REGS * 4);
  xcp->regs = regs;
}

#endif /* CONFIG_ARCH_ADDRENV && CONFIG_ARCH_KERNEL_STACK */
