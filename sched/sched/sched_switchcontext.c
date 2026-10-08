/****************************************************************************
 * sched/sched/sched_switchcontext.c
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

#include "sched/sched.h"

#include <nuttx/sched_note.h>

#ifdef CONFIG_PERF_EVENTS
#  include <nuttx/perf.h>
#endif

#ifdef CONFIG_SPINLOCK_DEBUG
#  include <nuttx/spinlock.h>
#endif

#include "perf/perf.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_switch_context
 *
 * Description:
 *   This function is used to switch context between two tasks.
 *
 * Input Parameters:
 *   from - The TCB of the task to be suspended.
 *   to   - The TCB of the task to be resumed.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsched_switch_context(FAR struct tcb_s *from, FAR struct tcb_s *to)
{
#if defined(CONFIG_SCHED_SPORADIC) || \
    (defined(CONFIG_SCHED_TICKLESS) && CONFIG_RR_INTERVAL > 0)
  clock_t now = clock_systime_ticks();
#endif

  nxsched_checkstackoverflow(from);

#if CONFIG_RR_INTERVAL > 0 && defined(CONFIG_SCHED_TICKLESS)
  /* If the task being switched out uses round-robin scheduling, account
   * for the time it has consumed from its timeslice.
   */

  if (nxsched_get_policy(from) == TCB_FLAG_SCHED_RR)
    {
      nxsched_suspend_roundrobin(from, now);
    }
#endif

#ifdef CONFIG_SPINLOCK_DEBUG
  spinlock_switch_context(from);
#endif

#ifdef CONFIG_SCHED_SPORADIC
  /* Perform sporadic schedule operations */

  if (nxsched_get_policy(from) == TCB_FLAG_SCHED_SPORADIC &&
      from->sporadic != NULL)
    {
      nxsched_suspend_sporadic(from, now);
    }

  if (nxsched_get_policy(to) == TCB_FLAG_SCHED_SPORADIC &&
      to->sporadic != NULL)
    {
      nxsched_resume_sporadic(to, now);
    }
#endif

#if CONFIG_RR_INTERVAL > 0 && defined(CONFIG_SCHED_TICKLESS)
  /* If the task being switched in uses round-robin scheduling, restart
   * the timer for its remaining timeslice.
   */

  if (nxsched_get_policy(to) == TCB_FLAG_SCHED_RR)
    {
      nxsched_resume_roundrobin(to, now);
    }
#endif

  /* Indicate that the task has been suspended */

#ifdef CONFIG_SCHED_CRITMONITOR
  nxsched_suspend_critmon(from);
  nxsched_resume_critmon(to);
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION
  sched_note_suspend(from);
  sched_note_resume(to);
#endif

  /* Activate the incoming task's perf event context and deactivate the
   * outgoing task's.  The out hook also counts context switches.
   */

#ifdef CONFIG_PERF_EVENTS
  perf_event_task_sched_out(from);
  perf_event_task_sched_in(to);
#endif
}
