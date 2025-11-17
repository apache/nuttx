/****************************************************************************
 * arch/arm/src/arm_m/arm_doirq.c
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
#include <errno.h>

#include <nuttx/addrenv.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <arch/board/board.h>
#include <sched/sched.h>
#include "irq/irq.h"

#include "arm_internal.h"
#include "exc_return.h"
#include "nvic.h"
#include "psr.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* From user mode, the only reserved system call that is allowed is the
 * return from a signal handler that the kernel dispatched.  Without full
 * signal support the kernel dispatches no handler, so none is allowed.
 */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
#  define USER_SIGRETURN(tcb, cmd) \
     ((cmd) == SYS_signal_handler_return && (tcb)->xcp.sigreturn != 0)
#else
#  define USER_SIGRETURN(tcb, cmd) false
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Trustzone latency measurement via shared memory
 *
 * arm_doirq need to track Trustzone execution time:
 *
 * Secure arm_doirq:
 *   Entry: if incoming LR shows "Secure interrupted Non-secure"
 *          (bit0=1,bit6=0) → Secure starts, record secure_start
 *   Exit:  if outgoing LR shows "returning to Non-secure" (bit0=1,bit6=0)
 *          → Secure ends, record accumulate
 *
 * Non-secure arm_doirq:
 *   Entry: if incoming LR shows "Non-secure interrupted Secure"
 *          (bit0=0,bit6=1) → Secure was running and got interrupted,
 *   Exit:  if outgoing LR shows "returning to Secure" (bit0=0,bit6=1)
 *          → Secure resumes, record secure_start
 *
 * All data stored in shared SRAM (via linker symbol __trustzone_shared).
 ****************************************************************************/

#ifdef CONFIG_ARCH_TRUSTZONE_MONITOR
/* Helper: record Secure start (Secure begins/resumes execution) */

static inline_function void arm_enter_secure(void)
{
  if (g_trustzone_monitor.secure_start == 0)
    {
      g_trustzone_monitor.secure_start = perf_gettime();
    }
}

static inline_function void arm_leave_secure(void)
{
  if (g_trustzone_monitor.secure_start != 0)
    {
      clock_t start = g_trustzone_monitor.secure_start;
      clock_t now = perf_gettime();
      clock_t duration = now - start;

      g_trustzone_monitor.secure_start = 0;
      g_trustzone_monitor.secure_total += duration;
      g_trustzone_monitor.secure_count++;
      if (duration > g_trustzone_monitor.secure_max)
        {
          g_trustzone_monitor.secure_max = duration;
        }
    }
}

/****************************************************************************
 * Name: arm_enter_irq
 *
 * Description:
 *   Check EXC_RETURN at IRQ entry to track Secure execution time.
 *   - Secure side (bit0=1, bit6=0): Secure interrupted Non-secure →
 *                 Secure starts
 *   - Non-secure side (bit0=0, bit6=1): Non-secure interrupted Secure →
 *                                       Secure ends
 *
 ****************************************************************************/

static inline_function void arm_enter_irq(uint32_t exc_lr)
{
  bool exc_secure = (exc_lr & EXC_RETURN_EXC_SECURE) != 0;
  bool sec_stack  = (exc_lr & EXC_RETURN_SECURE_STACK) != 0;

  if (exc_secure && !sec_stack)
    {
      /* Secure exception interrupted Non-secure: Secure starts */

      arm_enter_secure();
    }
  else if (!exc_secure && sec_stack)
    {
      /* Non-secure exception interrupted Secure: Secure ends */

      arm_leave_secure();
    }
}

/****************************************************************************
 * Name: arm_leave_irq
 *
 * Description:
 *   Check EXC_RETURN at IRQ exit to track Secure execution time.
 *   - Secure side (bit0=1, bit6=0): returning to Non-secure → Secure ends
 *   - Non-secure side (bit0=0, bit6=1): returning to Secure →
 *                                       Secure resumes
 *
 ****************************************************************************/

static inline_function void arm_leave_irq(uint32_t exc_lr)
{
  bool exc_secure = (exc_lr & EXC_RETURN_EXC_SECURE) != 0;
  bool sec_stack = (exc_lr & EXC_RETURN_SECURE_STACK) != 0;

  if (exc_secure && !sec_stack)
    {
      /* Returning from Secure to Non-secure: Secure ends */

      arm_leave_secure();
    }
  else if (!exc_secure && sec_stack)
    {
      /* Returning from Non-secure to Secure: Secure resumes */

      arm_enter_secure();
    }
}

#else
#  define arm_enter_irq(exc_lr)
#  define arm_leave_irq(exc_lr)
#endif /* CONFIG_ARCH_TRUSTZONE_MONITOR */

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
/****************************************************************************
 * Name: arm_pendsv_attached
 *
 * Description:
 *   With high priority interrupts, PendSV is the way a high priority
 *   interrupt gets back into the OS, so a handler may be attached to it.
 *   But the OS also pends PendSV itself (up_schedule_sigaction() to deliver
 *   a signal to the running task, exception_direct()).  So PendSV is only
 *   dispatched if a handler was attached: otherwise it would end in
 *   irq_unexpected_isr() and a kernel panic.
 *
 ****************************************************************************/

static inline bool arm_pendsv_attached(void)
{
  int ndx = IRQ_TO_NDX(NVIC_IRQ_PENDSV);

  return ndx >= 0 && g_irqvector[ndx].handler != NULL &&
         g_irqvector[ndx].handler != irq_unexpected_isr;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

void exception_direct(void)
{
  int irq = getipsr();
  uint32_t exc_lr;

  __asm__ __volatile__("mov %0, lr" : "=r"(exc_lr));
  up_addrenv_enter_kernel();

  arm_enter_irq(exc_lr);

#if defined(CONFIG_ARCH_FPU) && defined(CONFIG_ARM_HAVE_MVE)
  __asm__ __volatile__
    (
      "mov r0, %0\n"
      "vmsr fpscr, r0\n"
      :
      : "i" (ARM_FPSCR_LTPSIZE_NONE)
      : "r0"
    );
#endif

  arm_ack_irq(irq);
  irq_dispatch(irq, NULL);

  if (g_running_tasks[this_cpu()] != this_task())
    {
      up_trigger_irq(NVIC_IRQ_PENDSV, 0);
    }

  if ((getreg32(NVIC_INTCTRL) & NVIC_INTCTRL_PENDSVSET) == 0)
    {
      /* No context switch and no PendSV pending, returning to the
       * same world we interrupted. Reverse the entry timing action.
       */

      arm_leave_irq(exc_lr);
    }

  up_addrenv_leave_kernel();
  UNUSED(exc_lr);
}

uint32_t *arm_doirq(int irq, uint32_t *regs)
{
  struct tcb_s **running_task = &g_running_tasks[this_cpu()];
  struct tcb_s *tcb;

  up_addrenv_enter_kernel();
  tcb = *running_task;

#ifdef CONFIG_BUILD_PROTECTED
  if (irq == NVIC_IRQ_SVCALL && (regs[REG_CONTROL] & CONTROL_NPRIV) != 0 &&
      regs[REG_R0] < CONFIG_SYS_RESERVED &&
      !USER_SIGRETURN(tcb, regs[REG_R0]))
    {
      regs[REG_R0] = -ENOSYS;
      up_addrenv_leave_kernel();
      return regs;
    }
#endif

  arm_enter_irq(regs[REG_EXC_RETURN]);

  /* This judgment proves that (*running_task)->xcp.regs
   * is invalid, and we can safely overwrite it.  On ARMv6-M,
   * SYS_restore_context issued with PRIMASK set arrives as an escalated
   * HardFault.
   */

#ifdef CONFIG_ARCH_ARMV6M
  if (!((irq == NVIC_IRQ_SVCALL || irq == NVIC_IRQ_HARDFAULT) &&
        regs[REG_R0] == SYS_restore_context))
#else
  if (!(NVIC_IRQ_SVCALL == irq && regs[REG_R0] == SYS_restore_context))
#endif
    {
      tcb->xcp.regs = regs;
    }

  board_autoled_on(LED_INIRQ);
#ifdef CONFIG_SUPPRESS_INTERRUPTS
  PANIC();
#else

  /* Acknowledge the interrupt */

  arm_ack_irq(irq);

  if (irq == NVIC_IRQ_PENDSV)
    {
#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
      /* Dispatch the PendSV interrupt, if a handler is attached */

      if (arm_pendsv_attached())
        {
          irq_dispatch(irq, regs);
        }
#endif

      up_irq_save();
    }
  else
    {
      irq_dispatch(irq, regs);
    }

  tcb = this_task();

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  if (tcb->sigdeliver && !tcb->xcp.saved_regs)
    {
      up_schedule_sigaction(tcb);
    }
#endif

  if (*running_task != tcb)
    {
#ifdef CONFIG_ARCH_ADDRENV
      /* Make sure that the address environment for the previously
       * running task is closed down gracefully (data caches dump,
       * MMU flushed) and set up the address environment for the new
       * thread at the head of the ready-to-run list.
       */

      addrenv_switch(tcb);
      tcb = this_task();
#endif

      /* Update scheduler parameters.
       * The arm-m architecture svc call will trigger an interrupt,
       * and the actual context switch is executed after doirq is completed,
       * so only the scheduling information needs to be updated in doirq.
       */

      nxsched_switch_context(*running_task, tcb);

      /* Record the new "running" task when context switch occurred.
       * g_running_tasks[] is only used by assertion logic for reporting
       * crashes.
       */

      *running_task = tcb;
    }

  regs = tcb->xcp.regs;
#endif

  board_autoled_off(LED_INIRQ);

#ifdef CONFIG_ARCH_TRUSTZONE_HYBRID
  if (((1 << this_cpu()) & CONFIG_ARCH_TRUSTZONE_CPU_BITMASK) == 0)
    {
      regs[REG_EXC_RETURN] &=
        ~(EXC_RETURN_EXC_SECURE | EXC_RETURN_SECURE_STACK);
    }
  else
    {
      regs[REG_EXC_RETURN] |=
        (EXC_RETURN_EXC_SECURE | EXC_RETURN_SECURE_STACK);
    }
#endif

  /* (*running_task)->xcp.regs is about to become invalid
   * and will be marked as NULL to avoid misusage.
   */

  (*running_task)->xcp.regs = NULL;
  arm_leave_irq(regs[REG_EXC_RETURN]);
  up_addrenv_leave_kernel();
  return regs;
}
