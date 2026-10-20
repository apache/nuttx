/****************************************************************************
 * sched/task/task_exit.c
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

#include <sched.h>
#include <debug.h>

#include <nuttx/sched_note.h>

#include "sched/sched.h"

#ifdef CONFIG_SMP
#  include "irq/irq.h"
#endif

#include "signal/signal.h"
#include "task/task.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_exit
 *
 * Description:
 *   This is a part of the logic used to implement _exit().  The full
 *   implementation of _exit() is architecture-dependent. The _exit()
 *   function also implements the bottom half of exit() and pthread_exit().
 *
 *   This function causes the currently running task (i.e., the task at the
 *   head of the ready-to-run list) to cease to exist.  This function should
 *   never be called from normal user code, but only from the architecture-
 *   specific implementation of exit.
 *
 *   Threads/tasks could also be terminated via pthread_cancel,
 *   task_delete(), and task_restart().  In the last two cases, the
 *   task will be terminated as though exit() were called.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   OK on success; or ERROR on failure
 *
 * Assumptions:
 *   Executing within a critical section established by the caller.
 *
 ****************************************************************************/

__jumpfunc__ int nxtask_exit(void)
{
  FAR struct tcb_s *dtcb;
  FAR struct tcb_s *rtcb;
  int ret;

  dtcb = this_task();

  sinfo("%s pid=%d,TCB=%p\n", get_task_name(dtcb),
        dtcb->pid, dtcb);

  /* Remove the TCB of the current task from the ready-to-run list.  A
   * context switch will definitely be necessary -- that must be done
   * by the architecture-specific logic.
   *
   * nxsched_remove_readytorun will mark the task at the head of the
   * ready-to-run with state == TSTATE_TASK_RUNNING
   */

#if CONFIG_SCHED_CRITMONITOR_MAXTIME_IRQDISABLE >= 0
  /* Close the IRQ-disabled measurement of the exiting task while it is
   * still the head of the ready-to-run list.  After
   * nxsched_remove_self(), running_task() returns the successor, whose
   * irqdis_start was taken before it went to sleep and has not been
   * refreshed by nxsched_resume_critmon() yet: closing it here would
   * charge the successor's whole sleep as IRQ-disabled time and also
   * leave its irqdis_count off by one.
   */

  nxsched_critmon_irqdisable(false, false, return_address(0));
#endif

  nxsched_remove_self(dtcb);

  /* Get the new task at the head of the ready to run list */

  rtcb = this_task();

  /* We are now in a bad state -- the head of the ready to run task list
   * does not correspond to the thread that is running.  Disabling pre-
   * emption on this TCB and marking the new ready-to-run task as not
   * running.
   *
   * We disable pre-emption here by directly incrementing the lockcount
   * (vs. calling sched_lock()).
   */

  rtcb->lockcount++;

  dtcb->task_state = TSTATE_TASK_INACTIVE;

  /* Update scheduler parameters. */

  nxsched_suspend_scheduler(dtcb, clock_systime_ticks());

  /* When task exits, need to trace before release tcb. */

#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
  sched_note_csection_leave(dtcb);
#endif
  sched_note_stop(dtcb);

  ret = nxsched_release_tcb(dtcb, atomic_read(&dtcb->flags) &
                            TCB_FLAG_TTYPE_MASK);

  /* Decrement the lockcount on rctb. */

  rtcb->lockcount--;

  return ret;
}
