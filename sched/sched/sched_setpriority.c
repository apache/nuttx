/****************************************************************************
 * sched/sched/sched_setpriority.c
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
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/arch.h>

#include "irq/irq.h"
#include "sched/sched.h"
#include "semaphore/semaphore.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  nxsched_running_setpriority
 *
 * Description:
 *   This function sets the priority of a running task.  This does nothing
 *   if we are increasing the priority of a running task.  If we are dropping
 *   the priority of a running task, then this could cause then next lower
 *   priority task to run,
 *
 *   NOTE: Setting a task's priority to the same value has a similar effect
 *   to sched_yield() -- The task will be moved to after all other tasks
 *   with the same priority.
 *
 * Input Parameters:
 *   tcb - the TCB of task to reprioritize.
 *   sched_priority - The new task priority
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline void nxsched_running_setpriority(FAR struct tcb_s *tcb,
                                               int sched_priority,
                                               bool notail)
{
  FAR struct tcb_s *nxttcb;
  bool preempt;

  /* Get the TCB of the next highest priority, ready to run task */

#ifdef CONFIG_SMP
  nxttcb = (FAR struct tcb_s *)dq_peek(list_readytorun());
#else
  nxttcb = tcb->flink;
#endif

  /* A context switch will occur:
   * CASE 1. The new priority of the running task becomes less than (or
   * equal, unless notail is set) to the next highest priority ready to run
   * task.
   * CASE 2. In SMP, the affinity of tcb has changed and no longer includes
   * the current cpu, also when no other task is ready to run.
   */

  preempt = nxttcb != NULL &&
            (notail ? sched_priority < nxttcb->sched_priority
                    : sched_priority <= nxttcb->sched_priority);

#ifdef CONFIG_SMP
  if ((tcb->affinity & (1U << tcb->cpu)) == 0 || preempt)
#else
  if (preempt)
#endif
    {
#ifdef CONFIG_SMP
      tcb->sched_priority = (uint8_t)sched_priority;

      /* If the task no longer is eligible to run on this CPU, then
       * we need to perform the context switch unconditionally.
       */

      if ((tcb == this_task()) && (tcb->affinity & (1U << tcb->cpu)) == 0)
        {
          bool switch_needed;

          switch_needed = nxsched_remove_readytorun(tcb);
          DEBUGASSERT(switch_needed == true);

          switch_needed = nxsched_add_readytorun(tcb);
          DEBUGASSERT(switch_needed == false);

          DEBUGASSERT(tcb != this_task());
          up_switch_context(this_task(), tcb);
          UNUSED(switch_needed);
        }
      else if (nxsched_deliver_task(this_cpu(), tcb->cpu,
                                    notail ? SWITCH_HIGHER : SWITCH_EQUAL))
        {
          up_switch_context(this_task(), tcb);
        }
#else
      FAR struct tcb_s *rtcb = this_task();

      if (nxsched_islocked_tcb(rtcb))
        {
          /* Move all tasks with the higher priority from the ready-to-run
           * list to the pending list.
           */

          do
            {
              bool check = nxsched_remove_readytorun(nxttcb);

              DEBUGASSERT(check == false);
              UNUSED(check);

              nxsched_add_prioritized(nxttcb, list_pendingtasks());
              nxttcb->task_state = TSTATE_TASK_PENDING;

              nxttcb = tcb->flink;
            }
          while (sched_priority < nxttcb->sched_priority);

          /* Change the task priority */

          tcb->sched_priority = (uint8_t)sched_priority;
        }
      else if (notail)
        {
          /* A context switch to a strictly higher-priority task will occur.
           * Place the lowered task at the head of its new priority level.
           */

          nxsched_remove_readytorun(tcb);
          tcb->sched_priority = (uint8_t)sched_priority;
          tcb->task_state = TSTATE_TASK_READYTORUN;
          nxsched_add_prioritized_head(tcb, list_readytorun());
          if (list_pendingtasks()->head)
            {
              nxsched_merge_pending();
            }

          up_switch_context(this_task(), rtcb);
        }
      else
        {
          /* A context switch will occur. */

          if (nxsched_reprioritize_rtr(tcb, sched_priority))
            {
              up_switch_context(this_task(), rtcb);
            }
        }
#endif
    }

  /* Otherwise, we can just change priority since it has no effect */

  else
    {
      /* Change the task priority */

      tcb->sched_priority = (uint8_t)sched_priority;
    }
}

/****************************************************************************
 * Name:  nxsched_readytorun_setpriority
 *
 * Description:
 *   This function sets the priority of a ready-to-run task.  This may alter
 *   the position of the task in the ready-to-run list and if the priority
 *   is increased, may cause the task to become running.
 *
 * Input Parameters:
 *   tcb - the TCB of task to reprioritize.
 *   sched_priority - The new task priority
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void nxsched_readytorun_setpriority(FAR struct tcb_s *tcb,
                                           int sched_priority,
                                           bool notail)
{
  FAR struct tcb_s *rtcb;

  rtcb = this_task();

  if (notail)
    {
      dq_rem((FAR dq_entry_t *)tcb, list_readytorun());
      tcb->sched_priority = (uint8_t)sched_priority;
      tcb->task_state = TSTATE_TASK_READYTORUN;
      nxsched_add_prioritized_head(tcb, list_readytorun());
      return;
    }

#ifdef CONFIG_SMP
  dq_rem((FAR struct dq_entry_s *)tcb, list_readytorun());
  tcb->sched_priority = sched_priority;
  if (nxsched_add_readytorun(tcb))
#else
  if (nxsched_reprioritize_rtr(tcb, sched_priority))
#endif
    {
      up_switch_context(this_task(), rtcb);
    }
}

/****************************************************************************
 * Name:  nxsched_blocked_setpriority
 *
 * Description:
 *   Change the priority of a blocked tasks.  The only issue here is that
 *   the task may like in a prioritized or an non-prioritized queue.
 *
 * Input Parameters:
 *   tcb - the TCB of task to reprioritize.
 *   sched_priority - The new task priority
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline void nxsched_blocked_setpriority(FAR struct tcb_s *tcb,
                                               int sched_priority)
{
  FAR dq_queue_t *tasklist;
  tstate_t task_state = (tstate_t)tcb->task_state;

  /* CASE 3a. The task resides in a prioritized list. */

  tasklist = TLIST_BLOCKED(tcb);
  if (TLIST_ISPRIORITIZED(task_state))
    {
      FAR struct addrenv_s *oldenv = NULL;
      bool selected = false;

      /* The wait list of a semaphore can be in the address environment of
       * the waiter only.
       */

      if (task_state == TSTATE_WAIT_SEM)
        {
          selected = nxsem_waiter_select(tcb, &oldenv);
        }

      /* Remove the TCB from the prioritized task list */

      dq_rem((FAR dq_entry_t *)tcb, tasklist);

      /* Change the task priority */

      tcb->sched_priority = (uint8_t)sched_priority;

      /* Put it back into the prioritized list at the correct position. */

      nxsched_add_prioritized(tcb, tasklist);

      if (selected)
        {
          nxsem_waiter_restore(this_task(), oldenv);
        }
    }

  /* CASE 3b. The task resides in a non-prioritized list. */

  else
    {
      /* Just change the task's priority */

      tcb->sched_priority = (uint8_t)sched_priority;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name:  nxsched_set_priority
 *
 * Description:
 *   This function sets the priority of a specified task.
 *
 *   NOTE: Setting a task's priority to the same value has a similar effect
 *   to sched_yield() -- The task will be moved to after all other tasks
 *   with the same priority.
 *
 * Input Parameters:
 *   tcb - the TCB of task to reprioritize.
 *   sched_priority - The new task priority
 *
 * Returned Value:
 *   On success, nxsched_set_priority() returns 0 (OK). On error, a negated
 *   errno value is returned.
 *
 *  EINVAL The parameter 'param' is invalid or does not make sense for the
 *         current scheduling policy.
 *  EPERM  The calling task does not have appropriate privileges.
 *  ESRCH  The task whose ID is pid could not be found.
 *
 ****************************************************************************/

static int nxsched_set_priority_internal(FAR struct tcb_s *tcb,
                                         int sched_priority, bool notail)
{
  irqstate_t flags;
  int ret = OK;

  /* Verify that the requested priority is in the valid range */

  if (sched_priority < SCHED_PRIORITY_MIN ||
      sched_priority > SCHED_PRIORITY_MAX)
    {
      ret = -EINVAL;
    }
  else
    {
      /* We need to assure that there there is no interrupt activity while
       * performing the following.
       */

      flags = enter_critical_section();

      /* There are three major cases (and two sub-cases) that must be
       * considered:
       */

      switch (tcb->task_state)
        {
          /* CASE 1. The task is running and a context switch may be caused
           * by the re-prioritization
           */

          case TSTATE_TASK_RUNNING:
            nxsched_running_setpriority(tcb, sched_priority, notail);
            break;

          /* CASE 2. The task is ready-to-run (but not running) and a context
           * switch may be caused by the re-prioritization
           */

          case TSTATE_TASK_READYTORUN:
            nxsched_readytorun_setpriority(tcb, sched_priority, notail);
            break;

          /* CASE 3. The task is not in the ready to run list.  Changing its
           * Priority cannot effect the currently executing task.
           */

          default:
            nxsched_blocked_setpriority(tcb, sched_priority);
            break;
        }

      leave_critical_section(flags);
    }

  return ret;
}

int nxsched_set_priority(FAR struct tcb_s *tcb, int sched_priority)
{
  return nxsched_set_priority_internal(tcb, sched_priority, false);
}

/****************************************************************************
 * Name:  nxsched_set_priority_notail
 *
 * Description:
 *   Set the priority of a specified task, placing a running or ready-to-run
 *   task at the head of its new priority level rather than the tail (and
 *   without reordering equal-priority ready peers).  Used when lowering a
 *   thread's priority via pthread_setschedprio() or upon unlocking a
 *   PTHREAD_PRIO_PROTECT mutex per POSIX XSH 2.8.4 and Ada D.2.3/D.5.1.
 *
 * Input Parameters:
 *   tcb - the TCB of task to reprioritize.
 *   sched_priority - The new task priority
 *
 * Returned Value:
 *   0 (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int nxsched_set_priority_notail(FAR struct tcb_s *tcb, int sched_priority)
{
  return nxsched_set_priority_internal(tcb, sched_priority, true);
}
