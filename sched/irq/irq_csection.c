/****************************************************************************
 * sched/irq/irq_csection.c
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

#include <nuttx/init.h>
#include <nuttx/spinlock.h>
#include <nuttx/sched_note.h>
#include <arch/irq.h>

#include "sched/sched.h"
#include "irq/irq.h"

/****************************************************************************
 * Public Data
 ****************************************************************************/

#undef g_schedlock
DEFINE_PER_CPU_BMP(rspinlock_t, g_schedlock) = RSPINLOCK_INITIALIZER;
#define g_schedlock this_cpu_var_bmp(g_schedlock)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION)
__jumpfunc__ void restore_critical_section(uint16_t count)
{
  /* If CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0,
   * start counting time of busy-waiting.
   */

  nxsched_critmon_busywait(true, return_address(0));

  rspin_restorelock(&g_schedlock, count);

  /* Get the lock, end counting busy-waiting */

  nxsched_critmon_busywait(false, return_address(0));

  if (!up_interrupt_context())
    {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
      sched_note_csection_enter(this_task());
#  endif
    }
}

uint16_t break_critical_section(void)
{
  FAR struct tcb_s *rtcb = running_task();

  /* If rtcb is NULL, it means rtcb has exited. */

  if (rtcb != NULL)
    {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
      sched_note_csection_leave(rtcb);
#  endif
    }

  return rspin_breaklock(&g_schedlock);
}

__jumpfunc__ irqstate_t enter_critical_section(void)
{
  irqstate_t flags;

  /* If CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0,
   * start counting time of busy-waiting.
   */

  nxsched_critmon_busywait(true, return_address(0));

  flags = enter_critical_section_notrace();

  /* Get the lock, end counting busy-waiting */

  nxsched_critmon_busywait(false, return_address(0));

  /* Start counting the IRQ-disabled duration.
   *
   * enter_critical_section_notrace() deliberately bypasses the irq_save()
   * wrapper where this accounting normally happens: in the non-SMP
   * configuration it expands to a bare up_irq_save(), and in the SMP
   * configuration to rspin_lock_irqsave_notrace(), neither of which
   * accounts for the time.  Do it explicitly here so that the critical
   * sections entered through this function are measured as well.
   */

  nxsched_critmon_irqdisable(true, false, return_address(0));

  if (!up_interrupt_context())
    {
      if (RSPINLOCK_COUNT(g_schedlock.local_val) == 1)
        {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
          sched_note_csection_enter(this_task());
#  endif
        }
    }

  return flags;
}

__jumpfunc__ void leave_critical_section(irqstate_t flags)
{
  if (!up_interrupt_context())
    {
      if (RSPINLOCK_COUNT(g_schedlock.local_val) == 1)
        {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
          sched_note_csection_leave(this_task());
#  endif
        }
    }

  /* Stop counting the IRQ-disabled duration.  This must happen before
   * interrupts are actually re-enabled below, mirroring the ordering in
   * irq_restore().
   */

  nxsched_critmon_irqdisable(false, false, return_address(0));

  leave_critical_section_notrace(flags);
}
#endif
