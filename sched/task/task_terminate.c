/****************************************************************************
 * sched/task/task_terminate.c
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
#include <errno.h>

#include <nuttx/queue.h>
#include <nuttx/sched.h>
#include <nuttx/irq.h>
#include <nuttx/sched_note.h>

#include "sched/sched.h"
#include "signal/signal.h"
#include "task/task.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_SMP
struct terminat_arg_s
{
  pid_t pid;
  bool need_restore;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int terminat_handler(FAR void *cookie)
{
  FAR struct terminat_arg_s *arg = cookie;
  pid_t pid = arg->pid;
  FAR struct tcb_s *tcb;
  irqstate_t flags;

  flags = enter_critical_section();
  tcb = nxsched_get_tcb(pid);

  if (!tcb)
    {
      /* There is no TCB with this pid or, if there is, it is not a task. */

      leave_critical_section(flags);
      return -ESRCH;
    }

  /* The thread can have entered a system call meanwhile: then it ends
   * when the call is over.  It does not run now, so its flags can change.
   * A thread in its own end keeps TCB_FLAG_EXIT_PROCESSING: it can have
   * set the flag itself.
   */

  if (nxtask_kcancel_notify(tcb))
    {
      if (!nxtask_kcancel_exiting(tcb))
        {
          atomic_and(&tcb->shared_flags, ~TCB_FLAG_EXIT_PROCESSING);
        }

      if (arg->need_restore)
        {
          atomic_and(&tcb->shared_flags, ~TCB_FLAG_CPU_LOCKED);
        }

      leave_critical_section(flags);
      return -EINPROGRESS;
    }

  /* The task is stopped here and can no longer rearm its wait timer.
   * Cancel it before the task leaves its list, so a pending timeout
   * cannot wake it again.
   */

  tcb_timer_cancel(tcb);

  /* Switch to the next task if the running task was removed */

  if (nxsched_remove_readytorun(tcb))
    {
      up_switch_context(this_task(), tcb);
    }

  leave_critical_section(flags);
  return OK;
}
#endif

static inline_function int remove_running_task(FAR struct tcb_s *dtcb)
{
  int           ret = OK;
  tstate_t task_state = dtcb->task_state;
  irqstate_t  flags = enter_critical_section();

#ifdef CONFIG_SMP
  if (task_state == TSTATE_TASK_RUNNING && dtcb->cpu != this_cpu())
    {
      struct terminat_arg_s arg;
      int32_t tcb_flags;

      tcb_flags = atomic_or(&dtcb->shared_flags, TCB_FLAG_CPU_LOCKED);
      arg.pid = dtcb->pid;
      arg.need_restore = (tcb_flags & TCB_FLAG_CPU_LOCKED) == 0;

      ret = nxsched_cpu_call_single(dtcb->cpu, terminat_handler, &arg);
      if (ret >= 0)
        {
          if ((tcb_flags & TCB_FLAG_CPU_LOCKED) == 0)
            {
              atomic_and(&dtcb->shared_flags, ~TCB_FLAG_CPU_LOCKED);
            }

          dtcb->task_state = task_state;
        }
    }
  else
#endif
    {
      /* Cancel the wait timer before dtcb leaves its wait list: once
       * the critical section is left, a pending timer interrupt would
       * run the timeout handler on a TCB that is in no list but still
       * shows its old wait state, and put it back into g_readytorun.
       */

      tcb_timer_cancel(dtcb);
      nxsched_remove_readytorun(dtcb);
      dtcb->task_state = task_state;
    }

  leave_critical_section(flags);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_terminate
 *
 * Description:
 *   This function causes a specified task to cease to exist.  Its stack and
 *   TCB will be deallocated.  This function is the internal implementation
 *   of the task_delete() function.  It includes and additional parameter
 *   to determine if blocking is permitted or not.
 *
 *   This function is the final function called all task termination
 *   sequences.  nxtask_terminate() is called only from task_delete() and
 *   from nxtask_exit().
 *
 *   The path through nxtask_exit() supports the final stops of the exit(),
 *   _exit(), and pthread_exit
 *
 *   - pthread_exit().  Calls _exit()
 *   - exit(). Calls _exit()
 *   - _exit().  Calls nxtask_exit() making the currently running task
 *     non-running. nxtask_exit then calls nxtask_terminate() to terminate
 *     the non-running task.
 *
 * Input Parameters:
 *   pid - The task ID of the task to delete.  A pid of zero
 *         signifies the calling task.
 *
 * Returned Value:
 *   OK on success; or ERROR on failure
 *
 *   This function can fail if the provided pid does not correspond to a
 *   task (errno is not set)
 *
 ****************************************************************************/

int nxtask_terminate(pid_t pid)
{
  FAR struct tcb_s *dtcb;
  irqstate_t flags;
  int ret;

  flags = enter_critical_section();

  /* Find for the TCB associated with matching PID */

  dtcb = nxsched_get_tcb(pid);
  if (!dtcb || (atomic_or(&dtcb->shared_flags, TCB_FLAG_EXIT_PROCESSING) &
                TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      leave_critical_section(flags);
      return -ESRCH;
    }

  /* The thread can have entered a system call since the caller looked at
   * it (pthread_completejoin() can block): it ends when the call is over.
   * A thread in its own end keeps TCB_FLAG_EXIT_PROCESSING.
   */

  if (nxtask_kcancel_notify(dtcb))
    {
      if (!nxtask_kcancel_exiting(dtcb))
        {
          atomic_and(&dtcb->shared_flags, ~TCB_FLAG_EXIT_PROCESSING);
        }

      leave_critical_section(flags);
      return OK;
    }

  /* Remove dtcb from tasklist, let remove_readtorun() do the job */

  leave_critical_section(flags);

  ret = remove_running_task(dtcb);
  if (ret == -EINPROGRESS)
    {
      /* It entered a system call meanwhile, and it ends when the call
       * is over (terminat_handler()).
       */

      return OK;
    }
  else if (ret < 0)
    {
      /* Already terminate */

      return ret;
    }

  nxtask_exithook(dtcb, EXIT_SUCCESS);

  /* Since all tasks pass through this function as the final step in their
   * exit sequence, this is an appropriate place to inform any
   * instrumentation layer that the task no longer exists.
   */

  sched_note_stop(dtcb);

  /* Deallocate its TCB */

  return nxsched_release_tcb(dtcb, dtcb->flags & TCB_FLAG_TTYPE_MASK);
}
