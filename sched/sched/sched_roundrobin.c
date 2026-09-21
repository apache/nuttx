/****************************************************************************
 * sched/sched/sched_roundrobin.c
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
#include <stdbool.h>
#include <sched.h>
#include <sys/param.h>
#include <assert.h>

#include <nuttx/sched.h>
#include <nuttx/clock.h>
#include <nuttx/percpu.h>
#include <nuttx/atomic.h>

#include "sched/sched.h"

#if CONFIG_RR_INTERVAL > 0

#ifdef CONFIG_SMP

/****************************************************************************
 * Private Data
 ****************************************************************************/

struct roundrobin_call_s
{
  struct cpu_call_data_s data;
  pid_t                  pid;
  atomic_t               pending;
};

static DEFINE_PER_CPU_SMP(struct roundrobin_call_s, g_call_data);

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct roundrobin_arg_s
{
  pid_t pid;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int nxsched_roundrobin_handler(FAR void *cookie)
{
  FAR struct roundrobin_call_s *call = cookie;
  pid_t pid = call->pid;
  FAR struct tcb_s *tcb;
  irqstate_t flags;

  atomic_set_release(&call->pending, false);

  flags = enter_critical_section();
  tcb = nxsched_get_tcb(pid);

  if (!tcb || tcb->task_state == TSTATE_TASK_INVALID ||
      (atomic_read(&tcb->shared_flags) & TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      /* There is no TCB with this pid or, if there is, it is not a task. */

      nxsched_put_tcb(tcb);
      leave_critical_section(flags);
      return OK;
    }

  if (tcb->task_state == TSTATE_TASK_RUNNING && tcb->cpu == this_cpu() &&
      nxsched_switch_running(tcb->cpu, true))
    {
      up_switch_context(this_task(), tcb);
    }

  nxsched_put_tcb(tcb);
  leave_critical_section(flags);
  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  nxsched_process_roundrobin
 *
 * Description:
 *   Check if the currently executing task has exceeded its time slice.
 *
 * Input Parameters:
 *   tcb - The TCB of the currently executing task
 *   ticks - The number of ticks that have elapsed on the interval timer.
 *   noswitches - True: Can't do context switches now.
 *
 * Returned Value:
 *   The number if ticks remaining until the next time slice expires.
 *   CLOCK_MAX is returned if there is no time slicing (i.e., the task at
 *   the head of the ready-to-run list does not support round robin
 *   scheduling).
 *
 *   The value one may returned under certain circumstances that probably
 *   can't happen.  The value one is the minimal timer setup and it means
 *   that a context switch is needed now, but cannot be performed because
 *   noswitches == true.
 *
 * Assumptions:
 *   - Interrupts are disabled
 *   - The task associated with TCB uses the round robin scheduling
 *     policy
 *
 ****************************************************************************/

clock_t nxsched_process_roundrobin(FAR struct tcb_s *tcb, clock_t ticks,
                                   bool noswitches)
{
  clock_t ret;
  int decr;

  /* How much can we decrement the timeslice delay?  If 'ticks' is greater
   * than the timeslice value, then we ignore any excess amount.
   *
   * 'ticks' should not be greater than the remaining timeslice.  But that
   * event seems to be possible, perhaps in cases where pre-emption has been
   * disabled or the noswitches flag is set.  This might cause jitter of a
   * few ticks in the slicing because the excess amount is not handled.
   */

  DEBUGASSERT(tcb != NULL);
  decr = MIN(tcb->timeslice, ticks);

  /* Decrement the timeslice counter */

  tcb->timeslice -= decr;

  /* Did decrementing the timeslice counter cause the timeslice to expire? */

  ret = tcb->timeslice;
  if (tcb->timeslice <= 0 && !nxsched_islocked_tcb(tcb))
    {
      /* We will also suppress context switches if we were called via one
       * of the unusual cases handled by nxsched_reassess_timer().  In that
       * case, we will return a value of one so that the timer will expire
       * as soon as possible and we can perform this action in the normal
       * timer expiration context.
       *
       * This is kind of kludge, but I am not to concerned because I hope
       * that the situation is impossible or at least could only occur on
       * rare corner-cases.
       */

      if (noswitches)
        {
          ret = 0;
        }
      else
        {
          /* Reset the timeslice. */

          tcb->timeslice = MSEC2TICK(CONFIG_RR_INTERVAL);
          ret = tcb->timeslice;

          /* We know we are at the head of the ready to run prioritized
           * list.  We must be the highest priority task eligible for
           * execution.  Check the next task in the ready to run list.  If
           * it is the same priority, then we need to relinquish the CPU and
           * give that task a shot.
           */

          FAR struct tcb_s *rtcb = this_task();

#ifdef CONFIG_SMP
          /* In SMP mode, the running task is in g_assignedtasks[cpu], not
           * in the ready-to-run list.  Therefore, tcb->flink is NULL and
           * we cannot check it to find the next task.  If the task is
           * running on a different CPU, send an SMP call to that CPU.
           * Otherwise, directly call nxsched_switch_running() to find the
           * directly call nxsched_switch_running() to find the next eligible
           * task from the ready-to-run list and switch to it.
           */

          DEBUGASSERT(tcb->task_state == TSTATE_TASK_RUNNING);
          if (tcb->cpu != this_cpu())
            {
              FAR struct roundrobin_call_s *call =
                &per_cpu_var_smp(g_call_data, tcb->cpu);

              if (atomic_xchg(&call->pending, true))
                {
                  return ret;
                }

              call->pid = tcb->pid;
              nxsched_cpu_call_init(&call->data,
                                    nxsched_roundrobin_handler, call);
              nxsched_cpu_call_single_async(tcb->cpu, &call->data);
            }
          else if (nxsched_switch_running(tcb->cpu, true))
            {
              up_switch_context(this_task(), rtcb);
            }
#else
          /* Just resetting the task priority to its current value.
           * This will cause the task to be rescheduled behind any
           * other tasks at the same priority.
           */

          if (tcb->flink &&
              tcb->flink->sched_priority >= tcb->sched_priority)
            {
              if (nxsched_reprioritize_rtr(tcb, tcb->sched_priority))
                {
                  up_switch_context(this_task(), rtcb);
                }
            }
#endif
        }
    }
  else if (tcb->timeslice == 0)
    {
      ret = CLOCK_MAX;
    }

  return ret;
}

#ifdef CONFIG_SCHED_TICKLESS

/****************************************************************************
 * Name:  nxsched_suspend_roundrobin
 *
 * Description:
 *   Called when a task using round-robin scheduling is being switched out.
 *   Accounts for the time consumed since the timeslice was last assessed
 *   so that only actual CPU execution time is charged against the task.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread that is being suspended.
 *
 * Returned Value:
 *   None
 *
 * Assumption:
 *   This function is called from the critical section.
 *
 ****************************************************************************/

void nxsched_suspend_roundrobin(FAR struct tcb_s *tcb)
{
  clock_t now     = clock_systime_ticks();
  clock_t elapsed = now - tcb->rr_starttime;

  nxsched_process_roundrobin(tcb, elapsed, true);
}

/****************************************************************************
 * Name:  nxsched_resume_roundrobin
 *
 * Description:
 *   Called when a task using round-robin scheduling is being switched in.
 *   Restarts the scheduler timer for the task's remaining timeslice so
 *   that the timer is always armed while an RR task is running.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread that is being resumed.
 *
 * Returned Value:
 *   None
 *
 * Assumption:
 *   This function is called from the critical section.
 *
 ****************************************************************************/

void nxsched_resume_roundrobin(FAR struct tcb_s *tcb)
{
  clock_t now = clock_systime_ticks();

  DEBUGASSERT(tcb->timeslice >= 0);
  tcb->rr_starttime = now;
  nxsched_timer_start(now, tcb->timeslice);
}

#endif /* CONFIG_SCHED_TICKLESS */

#endif /* CONFIG_RR_INTERVAL > 0 */
