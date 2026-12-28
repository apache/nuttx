/****************************************************************************
 * arch/arm/src/arm_a_r/arm_initialstate.c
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
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/tls.h>

#include <sched/sched.h>

#include "arm.h"
#include "arm_internal.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(CONFIG_UP) && CONFIG_ARCH_INTERRUPTSTACK > 7
#  ifdef ARCH_INTERRUPTSTACK_SECTION
uint8_t aligned_data(STACKFRAME_ALIGN) g_intstackalloc[INTSTACK_SIZE]
  locate_data(ARCH_INTERRUPTSTACK_SECTION);
#  else
uint8_t aligned_data(STACKFRAME_ALIGN) g_intstackalloc[INTSTACK_SIZE];
#  endif
#  if defined(CONFIG_ARCH_TRUSTZONE_SECURE) || \
      defined(CONFIG_ARCH_HIPRI_INTERRUPT)
#    ifdef ARCH_INTERRUPTSTACK_SECTION
uint8_t aligned_data(STACKFRAME_ALIGN) g_fiqstackalloc[INTSTACK_SIZE]
  locate_data(ARCH_INTERRUPTSTACK_SECTION);
#    else
uint8_t aligned_data(STACKFRAME_ALIGN) g_fiqstackalloc[INTSTACK_SIZE];
#    endif
#  endif
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_initial_state
 *
 * Description:
 *   A new thread is being started and a new TCB has been created. This
 *   function is called to initialize the processor specific portions of
 *   the new TCB.
 *
 *   This function must setup the initial architecture registers and/or
 *   stack so that execution will begin at tcb->start on the next context
 *   switch.
 *
 ****************************************************************************/

void up_initial_state(struct tcb_s *tcb)
{
  struct xcptcontext *xcp = &tcb->xcp;
  uintptr_t topstack;
  uint32_t cpsr;
#ifdef CONFIG_ARCH_KERNEL_STACK
  uint32_t *kstack = xcp->kstack;
#endif

  /* Initialize the initial exception register context structure */

  memset(xcp, 0, sizeof(struct xcptcontext));

  /* Initialize the idle thread stack */

  if (tcb->pid == IDLE_PROCESS_ID)
    {
      tcb->stack_alloc_ptr = (void *)(g_idle_topstack -
                                      CONFIG_IDLETHREAD_STACKSIZE);
      tcb->stack_base_ptr  = tcb->stack_alloc_ptr;
      tcb->adj_stack_size  = CONFIG_IDLETHREAD_STACKSIZE;

#if __ARM_ARCH >= 7
      /* TPIDRURW does not exist before ARMv7; tls_get_info() falls back
       * to the current TCB on those cores.
       */

      CP15_SET(TPIDRURW, (uintptr_t)tcb->stack_alloc_ptr +
                         sizeof(struct tls_info_s));
#endif

#ifdef CONFIG_STACK_COLORATION
      /* If stack debug is enabled, then fill the stack with a
       * recognizable value that we can use later to test for high
       * water marks.
       */

      arm_stack_color(tcb->stack_alloc_ptr, 0);
#endif /* CONFIG_STACK_COLORATION */

      return;
    }

  topstack = (uintptr_t)tcb->stack_base_ptr + tcb->adj_stack_size;

#ifdef CONFIG_ARCH_KERNEL_STACK
  xcp->kstack = kstack;

  /* A user process in a kernel build keeps its register save area on its own
   * kernel stack, not at the top of its user stack.  Two reasons:
   *
   *   - The area must not be user-writable.  It holds the CPSR the thread is
   *     resumed with, so a task that could scribble on it could resume
   *     itself in a privileged mode.
   *   - The kernel must be able to write it without regard to which address
   *     environment is current, and without regard to what the user stack
   *     already contains.  A fork() child inherits the parent's stack
   *     address, so the top of "its" stack is occupied by the parent's live
   *     frames -- including the exception frame the child is built from,
   *     which sits just below the caller's stack pointer.  Zeroing
   *     XCPTCONTEXT_SIZE bytes there would destroy both.
   *
   * This is what risc-v and arm64 already do; see riscv_initialstate.c.
   */

  if (kstack != NULL)
    {
      topstack = (uintptr_t)kstack + ARCH_KERNEL_STACKSIZE;
    }
#endif

  /* Initialize the context registers to the top of whichever stack holds the
   * save area
   */

  xcp->regs = (void *)(topstack - XCPTCONTEXT_SIZE);

  /* Initialize the xcp registers */

  memset(xcp->regs, 0, XCPTCONTEXT_SIZE);

  /* Save the initial stack pointer.  The thread itself always starts on its
   * user stack, whichever stack the save area came off.
   */

  xcp->regs[REG_SP] = (uint32_t)tcb->stack_base_ptr +
                                tcb->adj_stack_size;

  /* Save the task entry point */

  xcp->regs[REG_PC] = (uint32_t)tcb->start;

  /* If this task is running PIC, then set the PIC base register to the
   * address of the allocated D-Space region.
   */

#ifdef CONFIG_PIC
  if (tcb->dspace != NULL)
    {
      /* Set the PIC base register (R9) to the address of the allocated
       * D-Space region.
       */

      xcp->regs[REG_PIC] = (uint32_t)tcb->dspace->region;
    }
#endif

  /* Set supervisor-mode and disable FIQs, regardless of how NuttX is
   * configured and of what kind of thread is being started.  That is
   * because all threads, even user-mode threads will start in kernel
   * trampoline at nxtask_start() or pthread_start().  The thread's
   * privileges will be dropped before transitioning to user code.
   */

  cpsr = PSR_MODE_SYS;

  /* Enable or disable interrupts, based on user configuration */

#ifdef CONFIG_SUPPRESS_INTERRUPTS
  /* Disable interrupts (both IRQs and FIQs) */

  cpsr |= (PSR_I_BIT | PSR_F_BIT);

#elif !defined(CONFIG_ARCH_HIPRI_INTERRUPT) && !defined(CONFIG_ARCH_TRUSTZONE_SECURE)
  /* Leave IRQs enabled (Also FIQs if CONFIG_ARCH_TRUSTZONE_SECURE or
   * CONFIG_ARCH_HIPRI_INTERRUPT is selected)
   */

  cpsr |= PSR_F_BIT;
#endif

#ifdef CONFIG_ARM_THUMB
  cpsr |= PSR_T_BIT;
#endif

#ifdef CONFIG_ENDIAN_BIG
  cpsr |= PSR_E_BIT;
#endif /* CONFIG_ENDIAN_BIG */

  xcp->regs[REG_CPSR] = cpsr;
}
