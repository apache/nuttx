/****************************************************************************
 * arch/risc-v/src/common/riscv_doirq.c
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

#include <nuttx/irq.h>
#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <arch/barriers.h>
#include <arch/board/board.h>
#include <sched/sched.h>

#include "riscv_internal.h"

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

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT

/* This config allows higher priority IRQ to interrupt lower priority ones.
 * It is mainly for single core MCU devices in FLAT or PROTECTED modes.
 */

/* Keep exceptions as non-preemptive and mask local interrupts */

#  define IRQ_DISPATCH(irq, regs)                           \
            {                                               \
              if (irq > RISCV_MAX_EXCEPTION)                \
                {                                           \
                  if (irq < RISCV_IRQ_EXT)                  \
                    {                                       \
                      up_disable_irq(irq);                  \
                    }                                       \
                  up_irq_enable();                          \
                }                                           \
              irq_dispatch(irq, regs);                      \
              if (irq > RISCV_MAX_EXCEPTION)                \
                {                                           \
                  up_irq_save();                            \
                  if (irq < RISCV_IRQ_EXT)                  \
                    {                                       \
                      up_enable_irq(irq);                   \
                    }                                       \
                }                                           \
            }
#else
#  define IRQ_DISPATCH(irq, regs)    irq_dispatch(irq, regs)
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static uintreg_t *riscv_doirq_top(int irq, uintreg_t *regs)
{
  struct tcb_s **running_task = &g_running_task;
  bool restore_context = false;
  struct tcb_s *tcb = this_task();

  board_autoled_on(LED_INIRQ);
#ifdef CONFIG_SUPPRESS_INTERRUPTS
  PANIC();
#else

  /* NOTE: In case of ecall, we need to adjust mepc in the context */

  if (irq >= RISCV_IRQ_ECALLU && irq <= RISCV_IRQ_ECALLM)
    {
      regs[REG_EPC] += 4;

#ifndef CONFIG_BUILD_FLAT
      if (irq == RISCV_IRQ_ECALLU && !USER_SIGRETURN(tcb, regs[REG_A0]))
        {
          regs[REG_A0] = -ENOSYS;
          board_autoled_off(LED_INIRQ);
          return regs;
        }
#endif

      if (regs[REG_A0] != SYS_restore_context)
        {
          (*running_task)->xcp.regs = regs;
        }
      else
        {
          restore_context = true;
        }
    }
  else
    {
      (*running_task)->xcp.regs = regs;

      /* The handler may use the vector unit, keep the vector state of the
       * interrupted code.
       */

      riscv_vpu_irq_enter(*running_task, regs);
    }

  /* Current regs non-zero indicates that we are processing an interrupt;
   * current_regs is also used to manage interrupt level context switches.
   *
   * An exception may occur while processing an interrupt. In this case,
   * current_regs will be non-NULL.
   */

  up_set_interrupt_context(true);
  UP_DMB();

  /* Deliver the IRQ */

  IRQ_DISPATCH(irq, regs);
  tcb = this_task();

  /* Check for a context switch. */

  if (*running_task != tcb || restore_context)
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

      /* Update scheduler parameters */

      nxsched_switch_context(*running_task, tcb);

      /* Record the new "running" task when context switch occurred.
       * g_running_tasks[] is only used by assertion logic for reporting
       * crashes.
       */

      *running_task = tcb;
    }
  else if (irq < RISCV_IRQ_ECALLU || irq > RISCV_IRQ_ECALLM)
    {
      /* Same task continues, give back its vector registers if the
       * handler has changed them.
       */

      riscv_vpu_irq_leave(tcb, regs);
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

/****************************************************************************
 * Public Functions
 ****************************************************************************/

uintreg_t *riscv_doirq(int irq, uintreg_t *regs)
{
  if (up_interrupt_context())
    {
      IRQ_DISPATCH(irq, regs);
      return regs;
    }

  return riscv_doirq_top(irq, regs);
}
