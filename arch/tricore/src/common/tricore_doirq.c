/****************************************************************************
 * arch/tricore/src/common/tricore_doirq.c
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
#include <assert.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/addrenv.h>
#include <nuttx/board.h>
#include <nuttx/tls.h>

#include <arch/barriers.h>
#include <arch/board/board.h>

#include <sched/sched.h>

#include "tricore_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Define a csa switch wrapper function for isr. */

#define TRICORE_INTERRUPT_DEFINE(isr)                                    \
  static inline_function void isr##_internal(void);                      \
  void isr(void)                                                         \
  {                                                                      \
    uintptr_t *regs =                                                    \
      tricore_csa2addr(tricore_mfcr(TRICORE_CPU_PCXI));                  \
    uintptr_t saved_pcx;                                                 \
    uintptr_t saved_lcx;                                                 \
    bool switch_csa;                                                     \
                                                                         \
    switch_csa = !(tricore_csa2addr(regs[REG_LPCXI])[REG_PSW] & PSW_IS); \
    if (switch_csa)                                                      \
      {                                                                  \
        uintptr_t istackbase = up_get_intstackbase(this_cpu());          \
                                                                         \
        saved_pcx = tricore_mfcr(TRICORE_CPU_PCXI);                      \
        saved_lcx = tricore_mfcr(TRICORE_CPU_LCX);                       \
        tricore_mtcr(TRICORE_CPU_FCX, tricore_addr2csa(istackbase));     \
        tricore_mtcr(TRICORE_CPU_LCX,                                    \
                     tricore_addr2csa(istackbase +                       \
                                      CONFIG_ARCH_INTERRUPTSTACK -       \
                                      FCD_RESERVE_SIZE));                \
        UP_ISB();                                                        \
      }                                                                  \
                                                                         \
    isr##_internal();                                                    \
                                                                         \
    if (switch_csa)                                                      \
      {                                                                  \
        if (g_switchcsa.pcx)                                             \
          {                                                              \
            saved_pcx = g_switchcsa.pcx;                                 \
            saved_lcx = g_switchcsa.lcx;                                 \
            g_switchcsa.pcx = 0;                                         \
          }                                                              \
        tricore_mtcr(TRICORE_CPU_PCXI, saved_pcx);                       \
        tricore_mtcr(TRICORE_CPU_FCX, saved_pcx + 1);                    \
        tricore_mtcr(TRICORE_CPU_LCX, saved_lcx);                        \
        UP_ISB();                                                        \
      }                                                                  \
    tricore_jump_backto_link();                                          \
  }                                                                      \
  static inline_function void isr##_internal(void)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct csa_info
{
  uintptr_t pcx;
  uintptr_t lcx;
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static DEFINE_PER_CPU_BSS_BMP(struct csa_info, g_switchcsa);
#define g_switchcsa this_cpu_var_bmp(g_switchcsa)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_IRQPRIO

/****************************************************************************
 * Name: tricore_irq_direct
 *
 * Description:
 *   Fast interrupt path (analogous to ARM-M exception_direct).
 *   Only dispatches the IRQ handler, no context switch.
 *   If a context switch is needed, triggers the scheduling GPSR which
 *   will execute after all higher-priority interrupts have returned.
 *
 ****************************************************************************/

TRICORE_INTERRUPT_DEFINE(tricore_irq_direct)
{
  int irq = tricore_irq_from_lasr();

  up_irq_enable();

  tricore_ack_irq(irq);
  irq_dispatch(irq, regs);

  if (g_running_task != this_task())
    {
      cpu_set_t cpuset;

      CPU_ZERO(&cpuset);
      CPU_SET(up_cpu_index(), &cpuset);
      up_trigger_irq(TRICORE_SCHEDIRQ, cpuset);
    }
}

#endif /* CONFIG_ARCH_IRQPRIO */

/****************************************************************************
 * Name: tricore_irq_sched
 *
 * Description:
 *   Context-switch interrupt path. Two dispatch schemes share this path
 *   with different roles, selected by CONFIG_ARCH_IRQPRIO.
 *
 *   CONFIG_ARCH_IRQPRIO=y:
 *     SRPN 1 -> tricore_irq_sched (lowest priority, task switch only),
 *     SRPN 2~MAX -> tricore_irq_direct (fast dispatch, nestable).
 *   CONFIG_ARCH_IRQPRIO=n:
 *     tricore_irq_sched does dispatch and task switch for all IRQs.
 *     No nesting support and no scheduling GPSR.
 *
 ****************************************************************************/

TRICORE_INTERRUPT_DEFINE(tricore_irq_sched)
{
  struct tcb_s **running_task = &g_running_task;
  struct tcb_s *tcb;
  uintptr_t *regs;
#ifndef CONFIG_ARCH_IRQPRIO
  int irq = tricore_irq_from_lasr();
#endif

  regs = tricore_csa2addr(
    tricore_csa2addr(tricore_mfcr(TRICORE_CPU_PCXI))[REG_LPCXI]);

  if (*running_task != NULL)
    {
      (*running_task)->xcp.regs = regs;
      tricore_store_pprs(*running_task);

#ifdef CONFIG_ARCH_IRQPRIO
      if ((*running_task)->sigdeliver && !(*running_task)->xcp.saved_regs)
        {
          up_schedule_sigaction(*running_task);
        }
#endif
    }

#ifdef CONFIG_ARCH_HIPRI_INTERRUPT
  up_irq_save();
  up_irq_enable();
#endif

  board_autoled_on(LED_INIRQ);

#ifndef CONFIG_ARCH_IRQPRIO
  tricore_ack_irq(irq);
  irq_dispatch(irq, regs);
#endif

  tcb = this_task();

  /* Check for a context switch. */

  if (*running_task != tcb)
    {
      /* Update scheduler parameters */

      nxsched_switch_context(*running_task, tcb);

#ifdef CONFIG_ARCH_ADDRENV
      /* Make sure that the address environment for the previously
       * running task is closed down gracefully (data caches dump,
       * MMU flushed) and set up the address environment for the new
       * thread at the head of the ready-to-run list.
       */

      addrenv_switch(tcb);
      tcb = this_task();
#endif

      /* Update the TLS pointer */

      tricore_set_tls_info((uintptr_t)tcb->stack_alloc_ptr +
                           sizeof(struct tls_info_s));

      /* Record the new "running" task when context switch occurred.
       * g_running_tasks[] is only used by assertion logic for reporting
       * crashes.
       */

      *running_task = tcb;
    }

  tricore_restore_pprs(tcb);
  g_switchcsa.pcx = tricore_addr2csa(tcb->xcp.regs + TC_CONTEXT_REGS);
  g_switchcsa.lcx = tricore_addr2csa((uintptr_t)tcb->stack_base_ptr +
                                     tcb->adj_stack_size -
                                     FCD_RESERVE_SIZE);

  tcb->xcp.regs = NULL;
  tricore_change_pprs(*running_task, UINT32_MAX);

  board_autoled_off(LED_INIRQ);
}
