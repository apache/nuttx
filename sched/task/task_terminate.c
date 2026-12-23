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
  FAR struct tcb_s *tcb;
  bool need_restore;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int terminat_handler(FAR void *cookie)
{
  FAR struct terminat_arg_s *arg = cookie;
  FAR struct tcb_s *tcb = arg->tcb;
  irqstate_t flags;

  flags = enter_critical_section();

  /* The thread can have entered a system call meanwhile: then it ends
   * when the call is over.  It does not run now, so its flags can change.
   * A thread in its own end keeps TCB_FLAG_EXIT_PROCESSING: it can have
   * set the flag itself.  A thread with TCB_FLAG_KILL_PROCESSING has no pid
   * any more: it must end here.
   */

  if ((atomic_read(&tcb->shared_flags) & TCB_FLAG_KILL_PROCESSING) == 0 &&
      nxtask_kcancel_notify(tcb))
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

  /* Switch to the next task if the running task was removed */

  if (nxsched_remove_readytorun(tcb))
    {
      up_switch_context(this_task(), tcb);
    }

  leave_critical_section(flags);
  return OK;
}
#endif

static inline_function int remove_running_task(FAR struct tcb_s *dtcb,
                                               FAR tstate_t *exit_state)
{
  int           ret = OK;
  irqstate_t  flags = enter_critical_section();

  *exit_state = dtcb->task_state;

#ifdef CONFIG_SMP
  if (*exit_state == TSTATE_TASK_RUNNING && dtcb->cpu != this_cpu())
    {
      struct terminat_arg_s arg;
      int32_t tcb_flags;

      tcb_flags = atomic_or(&dtcb->shared_flags, TCB_FLAG_CPU_LOCKED);
      arg.tcb = dtcb;
      arg.need_restore = (tcb_flags & TCB_FLAG_CPU_LOCKED) == 0;

      ret = nxsched_cpu_call_single(dtcb->cpu, terminat_handler, &arg);
      if (ret >= 0)
        {
          if ((tcb_flags & TCB_FLAG_CPU_LOCKED) == 0)
            {
              atomic_and(&dtcb->shared_flags, ~TCB_FLAG_CPU_LOCKED);
            }
        }
    }
  else
#endif
    {
      nxsched_remove_readytorun(dtcb);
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
  tstate_t exit_state;
  irqstate_t flags;
  bool kcancel;
  int ret;

  /* Find for the TCB associated with matching PID */

  dtcb = nxsched_get_tcb(pid);
  if (!dtcb || (atomic_or(&dtcb->shared_flags, TCB_FLAG_EXIT_PROCESSING) &
                TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      nxsched_put_tcb(dtcb);
      return -ESRCH;
    }

  /* Even if we decrease the reference count here, dtcb won't be released
   * elsewhere, because it already has TCB_FLAG_EXIT_PROCESSING.
   */

  nxsched_put_tcb(dtcb);

  flags = enter_critical_section();

  /* The thread can have entered a system call since the caller looked at
   * it (pthread_completejoin() can block): it ends when the call is over.
   * A thread in its own end keeps TCB_FLAG_EXIT_PROCESSING.  In both cases
   * the thread releases its pid itself.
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

  /* A user thread that the end of its process cancels can be in a system
   * call on another CPU, and then it needs its pid to end, and must not stop
   * at its last nxsched_put_tcb().  Release its pid when it is removed.
   */

  kcancel = nxtask_kcancel_target(dtcb);
  if (!kcancel)
    {
      /* Any other thread can hold TCB references.  It must run until its
       * last nxsched_put_tcb(), which stops it and wakes the wait in
       * nxsched_releasepid(): set the flag before that wait.
       */

      atomic_or(&dtcb->shared_flags, TCB_FLAG_KILL_PROCESSING);
    }

  leave_critical_section(flags);

  if (!kcancel)
    {
      nxsched_releasepid(pid);
    }

  /* Remove dtcb from tasklist, let remove_readtorun() do the job */

  ret = remove_running_task(dtcb, &exit_state);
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

  nxtask_exithook(dtcb, EXIT_SUCCESS, exit_state);

  if (kcancel)
    {
      nxsched_releasepid(pid);
    }

  /* Since all tasks pass through this function as the final step in their
   * exit sequence, this is an appropriate place to inform any
   * instrumentation layer that the task no longer exists.
   */

  sched_note_stop(dtcb);

  /* Deallocate its TCB */

  return nxsched_release_tcb(dtcb, dtcb->flags & TCB_FLAG_TTYPE_MASK);
}
