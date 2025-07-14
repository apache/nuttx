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
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) || defined(CONFIG_SMP)
rspinlock_t g_schedlock = RSPINLOCK_INITIALIZER;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: enter_critical_section_notrace
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) || defined(CONFIG_SMP)
irqstate_t enter_critical_section_notrace(void)
{
  return rspin_lock_irqsave(&g_schedlock);
}

void restore_critical_section(uint16_t count)
{
  /* If CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0,
   * start counting time of busy-waiting.
   */

  nxsched_critmon_busywait(true, return_address(0));

  rspin_restorelock(&g_schedlock, count);

  /* Get the lock, end counting busy-waiting */

  nxsched_critmon_busywait(false, return_address(0));

#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
      defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION)
  if (!up_interrupt_context())
    {
#    ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
      sched_note_csection_enter(this_task());
#    endif
#    if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
      nxsched_critmon_irqdisable(true, false, return_address(0));
#    endif
    }
#  endif
}

void break_critical_section(void)
{
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
      defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION)
  if (!up_interrupt_context())
    {
      FAR struct tcb_s *rtcb = this_task();

#    ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
      sched_note_csection_leave(rtcb);
#    endif
#    if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
      nxsched_critmon_irqdisable(false, false, return_address(0));
#    endif
    }
#  endif

  rspin_breaklock(&g_schedlock);
}
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION)
irqstate_t enter_critical_section(void)
{
  irqstate_t flags;

  /* If CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0,
   * start counting time of busy-waiting.
   */

  nxsched_critmon_busywait(true, return_address(0));

  flags = enter_critical_section_notrace();

  /* Get the lock, end counting busy-waiting */

  nxsched_critmon_busywait(false, return_address(0));

#  if defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) || \
      CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
  if (!up_interrupt_context())
    {
      if (rspin_lock_count(&g_schedlock) == 1)
        {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
          sched_note_csection_enter(this_task());
#  endif
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
          nxsched_critmon_irqdisable(true, false, return_address(0));
#  endif
        }
    }
#  endif

  return flags;
}
#endif

/****************************************************************************
 * Name: leave_critical_section_notrace
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) || defined(CONFIG_SMP)
void leave_critical_section_notrace(irqstate_t flags)
{
  rspin_unlock_irqrestore(&g_schedlock, flags);
}
#endif

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION)
void leave_critical_section(irqstate_t flags)
{
  if (!up_interrupt_context())
    {
      if (rspin_lock_count(&g_schedlock) == 1)
        {
#  ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
          sched_note_csection_leave(this_task());
#  endif
#  if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
          nxsched_critmon_irqdisable(false, false, return_address(0));
#  endif
        }
    }

  leave_critical_section_notrace(flags);
}
#endif

/****************************************************************************
 * Name: critical_section_count
 *
 * Description:
 *   get critical section count
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   Critical section count
 *
 ****************************************************************************/

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0 || \
    CONFIG_SCHED_CRITMONITOR_MAXTIME_BUSYWAIT >= 0 || \
    defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) || defined(CONFIG_SMP)
uint16_t critical_section_count(void)
{
  uint32_t val = atomic_read(&g_schedlock.val);

  /* The count belongs to the calling CPU only if it owns the lock. */

  if (RSPINLOCK_OWNER(val) != (uint32_t)this_cpu() + 1u)
    {
      return 0;
    }

  return RSPINLOCK_COUNT(val);
}
#endif
