/****************************************************************************
 * sched/sched/sched_suspend.c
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
#include <sched.h>
#include <assert.h>
#include <string.h>

#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/arch.h>
#include <nuttx/wdog.h>

#include "sched/sched.h"
#include "sched/queue.h"
#include "signal/signal.h"

#ifdef CONFIG_SMP
/****************************************************************************
 * Private Types
 ****************************************************************************/

struct suspend_arg_s
{
  pid_t pid;
  bool need_restore;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int nxsched_suspend_handler(FAR void *cookie)
{
  FAR struct suspend_arg_s *arg = cookie;
  FAR struct tcb_s *tcb;
  irqstate_t flags;

  flags = enter_critical_section();
  tcb = nxsched_get_tcb(arg->pid);

  if (!tcb || tcb->task_state == TSTATE_TASK_INVALID ||
      (atomic_read(&tcb->shared_flags) & TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      /* There is no TCB with this pid or, if there is, it is not a task. */

      leave_critical_section(flags);
      nxsched_put_tcb(tcb);
      return OK;
    }

  if (arg->need_restore)
    {
      atomic_and(&tcb->shared_flags, ~TCB_FLAG_CPU_LOCKED);
    }

  nxsched_remove_readytorun(tcb);

  tcb->task_state = TSTATE_TASK_STOPPED;
  dq_addlast((FAR dq_entry_t *)tcb, &g_stoppedtasks);

  leave_critical_section(flags);
  nxsched_put_tcb(tcb);
  return OK;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsched_suspend
 *
 * Description:
 *   Suspend/pause the specified thread.  This is normally calling indirectly
 *   via group_suspend_children();
 *
 ****************************************************************************/

void nxsched_suspend(FAR struct tcb_s *tcb)
{
  irqstate_t flags;
  bool switch_needed;
#ifdef CONFIG_ENABLE_ALL_SIGNALS
  FAR sq_entry_t *entry;
#endif

  DEBUGASSERT(tcb != NULL);

  flags = enter_critical_section();

  /* A task being terminated must not stop: nxtask_terminate() waits for
   * it to drop its TCB references.
   */

  if ((atomic_read(&tcb->shared_flags) & TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      leave_critical_section(flags);
      return;
    }

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  /* Check if received SIGCONT */

  sq_for_every(&tcb->sigpendactionq, entry)
    {
      FAR sigq_t *sigq = (FAR sigq_t *)entry;

      if (sigq->info.si_signo == SIGCONT)
        {
          leave_critical_section(flags);
          return;
        }
    }
#endif

  /* Check the current state of the task */

  if (tcb->task_state >= FIRST_BLOCKED_STATE &&
      tcb->task_state <= LAST_BLOCKED_STATE)
    {
#ifndef CONFIG_DISABLE_ALL_SIGNALS
      /* End a signal wait as a signal that the wait does not wait for:
       * the waiter reads the cause of its wake in its siginfo when it runs
       * again.  Else it reads a siginfo that nothing wrote.
       */

      if (tcb->task_state == TSTATE_WAIT_SIG)
        {
          if (tcb->sigunbinfo != NULL)
            {
              memset(tcb->sigunbinfo, 0, sizeof(siginfo_t));
              tcb->sigunbinfo->si_signo = SIGSTOP;
              tcb->sigunbinfo->si_code  = SI_USER;
            }

          sigemptyset(&tcb->sigwaitmask);
          wd_cancel(&tcb->waitdog);
        }
#endif

      /* Remove the TCB from the blocked task list. */

      nxsched_remove_blocked(tcb);

      /* Set the errno value to EINTR.  The task will be restarted in the
       * running or runnable state and will appear to have awakened from
       * the block state by a signal.
       */

      tcb->errcode = EINTR;

      /* Move the TCB to the g_stoppedtasks list. */

      tcb->task_state = TSTATE_TASK_STOPPED;
      dq_addlast((FAR dq_entry_t *)tcb, list_stoppedtasks());
    }
  else
    {
#ifdef CONFIG_SMP
      int cpu = this_cpu();
#endif
      FAR struct tcb_s *rtcb = this_task();

      /* The task was running or runnable before being stopped.  Simply
       * block it in the stopped state.  If tcb refers to this task, then
       * this action will block this task.
       * Before doing that make sure this is not the idle task,
       * descheduling that isn't going to end well.
       */

      DEBUGASSERT(!is_idle_task(tcb));

      /* Remove the tcb task from the ready-to-run list. */

#ifdef CONFIG_SMP
      if (tcb->task_state == TSTATE_TASK_RUNNING && tcb->cpu != cpu)
        {
          struct suspend_arg_s arg;

          arg.pid = tcb->pid;
          if (atomic_or(&tcb->shared_flags, TCB_FLAG_CPU_LOCKED) &
              TCB_FLAG_CPU_LOCKED)
            {
              arg.need_restore = false;
            }
          else
            {
              arg.need_restore = true;
            }

          nxsched_smp_call_single(tcb->cpu, nxsched_suspend_handler, &arg);
        }
      else
#endif
        {
          switch_needed = nxsched_remove_readytorun(tcb);

          if (switch_needed)
            {
#ifdef CONFIG_SMP
              nxsched_deliver_task(cpu, tcb->cpu, SWITCH_HIGHER);
#else
              nxsched_merge_pending();
#endif
            }

          /* Add the task to the specified blocked task list */

          tcb->task_state = TSTATE_TASK_STOPPED;
          dq_addlast((FAR dq_entry_t *)tcb, list_stoppedtasks());

          /* Now, perform the context switch if one is needed */

          if (switch_needed)
            {
              up_switch_context(this_task(), rtcb);
            }
        }
    }

  leave_critical_section(flags);
}
