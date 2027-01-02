/****************************************************************************
 * arch/arm/src/arm_m/arm_initialstate.c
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

#include <sys/types.h>
#include <assert.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <tls/tls.h>
#include <arch/arm_m/nvicpri.h>

#include "arm_internal.h"
#include "psr.h"
#include "exc_return.h"

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifndef CONFIG_UP
static uint32_t aligned_data(STACKFRAME_ALIGN)
g_cpu_idlestack[CONFIG_NCPUS - 1][CONFIG_IDLETHREAD_STACKSIZE >> 2];
#endif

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
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_cpu_idlestack
 *
 * Description:
 *   Set up the stack-related TCB fields of the IDLE task for the given CPU.
 *   CPU0 uses the linker-provided IDLE stack (g_idle_topstack), every other
 *   CPU uses its own entry of g_cpu_idlestack.  Shared by SMP (called from
 *   nx_start()) and BMP (called from up_initial_state() on each core).
 *
 * Input Parameters:
 *   cpu        - CPU index the IDLE task is being created for.
 *   tcb        - The TCB of the CPU IDLE task.
 *   stack_size - Requested IDLE stack size (CONFIG_IDLETHREAD_STACKSIZE).
 *
 ****************************************************************************/

int up_cpu_idlestack(int cpu, struct tcb_s *tcb, size_t stack_size)
{
  uintptr_t stack_alloc;

  DEBUGASSERT(cpu >= 0 && cpu < CONFIG_NCPUS && tcb != NULL);
  DEBUGASSERT(stack_size <= CONFIG_IDLETHREAD_STACKSIZE);

#ifndef CONFIG_UP
  if (cpu > 0)
    {
      stack_alloc = (uintptr_t)g_cpu_idlestack[cpu - 1];
    }
  else
#endif
    {
      stack_alloc = (uintptr_t)g_idle_topstack - CONFIG_IDLETHREAD_STACKSIZE;
    }

  tcb->adj_stack_size  = stack_size;
  tcb->stack_alloc_ptr = (void *)stack_alloc;
  tcb->stack_base_ptr  = tcb->stack_alloc_ptr;

#if defined(CONFIG_SMP) && defined(CONFIG_STACK_COLORATION)
  /* The secondary IDLE stack is not in use yet, colorize all of it */

  if (cpu > 0)
    {
      arm_stack_color(tcb->stack_alloc_ptr, tcb->adj_stack_size);
    }
#endif

  return OK;
}

/****************************************************************************
 * Name: up_initial_state
 *
 * Description:
 *   A new thread is being started and a new TCB
 *   has been created. This function is called to initialize
 *   the processor specific portions of the new TCB.
 *
 *   This function must setup the initial architecture registers
 *   and/or  stack so that execution will begin at tcb->start
 *   on the next context switch.
 *
 ****************************************************************************/

void up_initial_state(struct tcb_s *tcb)
{
  struct xcptcontext *xcp = &tcb->xcp;
#ifdef CONFIG_ARCH_KERNEL_STACK
  uint32_t *kstack = xcp->kstack;
#endif

  /* Initialize the initial exception register context structure */

  memset(xcp, 0, sizeof(struct xcptcontext));

  /* Initialize the idle thread stack */

  if (tcb->pid == IDLE_PROCESS_ID)
    {
      up_cpu_idlestack(this_cpu(), tcb, CONFIG_IDLETHREAD_STACKSIZE);

#ifdef CONFIG_STACK_COLORATION
      /* If stack debug is enabled, then fill the stack with a
       * recognizable value that we can use later to test for high
       * water marks.
       */

      arm_stack_color(tcb->stack_alloc_ptr, 0);
#endif /* CONFIG_STACK_COLORATION */

      return;
    }

#ifdef CONFIG_ARCH_KERNEL_STACK
  xcp->kstack = kstack;
#endif

  /* Initialize the context registers to stack top */

  xcp->regs = (void *)((uint32_t)tcb->stack_base_ptr +
                                 tcb->adj_stack_size -
                                 XCPTCONTEXT_SIZE);

  /* Initialize the xcp registers */

  memset(xcp->regs, 0, XCPTCONTEXT_SIZE);

  /* Save the initial stack pointer */

  xcp->regs[REG_SP]      = (uint32_t)tcb->stack_base_ptr +
                                     tcb->adj_stack_size;

#ifdef CONFIG_ARM_STACKCHECK
  /* Set the stack limit value */

  xcp->regs[REG_R10]     = (uint32_t)tcb->stack_alloc_ptr + 64;
#endif

#ifdef CONFIG_ARMV8M_STACKCHECK_HARDWARE
  /* Save the stack limit (restored on context switch) at the top of the
   * TLS region. The stack grows downward and TLS occupies the bottom of
   * the allocation, so an overflow faults here before it clobbers TLS
   * data instead of silently corrupting it first.
   */

  xcp->regs[REG_SPLIM]   = (uint32_t)tcb->stack_alloc_ptr + tls_size();
#endif

  /* Save the task entry point (stripping off the thumb bit) */

  xcp->regs[REG_PC]      = (uint32_t)tcb->start & ~1;

  /* Specify thumb mode */

  xcp->regs[REG_XPSR]    = ARM_XPSR_T;

  /* All tasks need to set pic address to special register */

#ifdef CONFIG_BUILD_PIC
  __asm__ ("mov %0, r9" : "=r"(xcp->regs[REG_R9]));
#endif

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

#ifdef CONFIG_NXFLAT
  /* Make certain that bit 0 is set in the main entry address.  This
   * is only an issue when NXFLAT is enabled.  NXFLAT doesn't know
   * anything about thumb; the addresses that NXFLAT sets are based
   * on file header info and won't have bit 0 set.
   */

  tcb->entry.main = (main_t)((uint32_t)tcb->entry.main | 1);
#endif
#endif /* CONFIG_PIC */

  /* All tasks start via a stub function in kernel space.  So all
   * tasks must start in privileged thread mode.  If CONFIG_BUILD_PROTECTED
   * is defined, then that stub function will switch to unprivileged
   * mode before transferring control to the user task.
   */

  xcp->regs[REG_EXC_RETURN] = EXC_RETURN_THREAD;

  xcp->regs[REG_CONTROL] = (getcontrol() & ~CONTROL_NPRIV) |
                            CONTROL_PACBTI_MASK;

#ifdef CONFIG_ARCH_FPU
  xcp->regs[REG_FPSCR]  |= ARM_FPSCR_LTPSIZE_NONE;
#endif /* CONFIG_ARCH_FPU */

  /* Enable or disable interrupts, based on user configuration */

#ifdef CONFIG_SUPPRESS_INTERRUPTS

#  ifdef CONFIG_ARCH_ARMV6M
  xcp->regs[REG_PRIMASK] = 1;
#  else
  xcp->regs[REG_BASEPRI] = NVIC_SYSH_DISABLE_PRIORITY;
#  endif

#else /* CONFIG_SUPPRESS_INTERRUPTS */

#  ifdef CONFIG_ARCH_ARMV6M
  xcp->regs[REG_PRIMASK] = 0;
#  else
  xcp->regs[REG_BASEPRI] = 0;
#  endif

#endif /* CONFIG_SUPPRESS_INTERRUPTS */

#if defined(CONFIG_BUILD_FLAT) && defined(CONFIG_ARCH_ADDRENV)
  xcp->nkernels = 1;
#endif
}

#ifndef CONFIG_UP
/****************************************************************************
 * Name: arm_switch_idlestack
 *
 * Description:
 *   Move a secondary core that is still on the shared reset stack (BMP)
 *   onto its own IDLE stack.  The callers' live frames are copied so that
 *   they still return on the new MSP.
 *
 ****************************************************************************/

static noinstrument_function noinline_function
void arm_switch_idlestack(void)
{
  uintptr_t boot_top = (uintptr_t)_vectors[0];
  uintptr_t sp = up_getsp();
  uintptr_t new_sp;

  if (this_cpu() == 0 || sp > boot_top ||
      sp <= boot_top - CONFIG_IDLETHREAD_STACKSIZE)
    {
      return;
    }

  new_sp = (uintptr_t)g_cpu_idlestack[this_cpu() - 1] +
           CONFIG_IDLETHREAD_STACKSIZE - (boot_top - sp);
  memcpy((void *)new_sp, (void *)sp, boot_top - sp);

  __asm__ __volatile__
    (
      "msr msp, %0\n"
      "isb sy\n"
      :
      : "r" (new_sp)
      : "memory");
}
#endif

#if CONFIG_ARCH_INTERRUPTSTACK > 7 || !defined(CONFIG_UP)
/****************************************************************************
 * Name: arm_initialize_stack
 *
 * Description:
 *   Move a BMP secondary core onto its own IDLE stack.  If interrupt stack
 *   is defined, the PSP and MSP need to be reinitialized.
 *
 ****************************************************************************/

void noinstrument_function arm_initialize_stack(void)
{
#if CONFIG_ARCH_INTERRUPTSTACK > 7
  uint32_t stacklim = up_get_intstackbase(this_cpu());
  uint32_t stack = stacklim + INTSTACK_SIZE;
  uint32_t tempa = 0;
  uint32_t tempb = 2;
#endif

#ifndef CONFIG_UP
  arm_switch_idlestack();
#endif

#if CONFIG_ARCH_INTERRUPTSTACK > 7
  __asm__ __volatile__
    (
      "mrs %1, CONTROL\n"
#ifdef CONFIG_ARCH_ARMV6M
      "lsr %1, %1, #2\n"
      "bcs 1f\n"
#else
      "tst %1, #2\n"
      "bne 1f\n"
#endif

      /* Initialize PSP */

      "mrs %1, msp\n"
      "msr psp, %1\n"
#ifdef CONFIG_ARCH_ARMV8M
#  ifdef CONFIG_ARMV8M_STACKCHECK_HARDWARE
      "mrs %1, msplim\n"
      "msr psplim, %1\n"
#  else
      "mov %1, #0\n"
      "msr psplim, %1\n"
#  endif
#endif
      "isb sy\n"

      /* Select PSP */

      "mrs %1, CONTROL\n"
      "orr %1, %2\n"
      "msr CONTROL, %1\n"
      "isb sy\n"

      /* Initialize MSP */

      "1:\n"
      "msr msp, %0\n"
#ifdef CONFIG_ARCH_ARMV8M
#  ifdef CONFIG_ARMV8M_STACKCHECK_HARDWARE
      "msr msplim, %3\n"
#  else
      "mov %1, #0\n"
      "msr msplim, %1\n"
#  endif
#endif
      "isb sy\n"
      :
#ifdef CONFIG_ARMV8M_STACKCHECK_HARDWARE
      : "r" (stack), "r" (tempa), "r" (tempb), "r" (stacklim)
#else
      : "r" (stack), "r" (tempa), "r" (tempb)
#endif
      : "memory");
#endif
}
#endif
