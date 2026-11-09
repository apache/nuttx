/****************************************************************************
 * sched/task/task_exithook.c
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

#include <aio.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <assert.h>
#include <debug.h>
#include <errno.h>

#include <nuttx/sched.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mm/mm.h>
#include <nuttx/semaphore.h>

#ifdef CONFIG_PERF_EVENTS
#  include <nuttx/perf.h>
#endif

#include "sched/sched.h"
#include "perf/perf.h"
#include "group/group.h"
#include "signal/signal.h"
#include "task/task.h"
#include "timer/timer.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_exitstatus
 *
 * Description:
 *   Report exit status when main task of a task group exits
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_CHILD_STATUS
static inline void nxtask_exitstatus(FAR struct task_group_s *group,
                                     pid_t pid, int status)
{
  FAR struct child_status_s *child;

  /* Check if the parent task group has suppressed retention of
   * child exit status information.
   */

  if ((atomic_read(&group->tg_flags) & GROUP_FLAG_NOCLDWAIT) == 0)
    {
      /* No.. Find the exit status entry for this task in the parent TCB */

      child = group_find_child(group, pid);
      if (child)
        {
          /* Save the exit status..  For the case of HAVE_GROUP_MEMBERS,
           * the child status will be as exited until the last member
           * of the task group exits.
           */

          child->ch_status = status;
        }
    }

  group->tg_exitcode = status;
}
#else

#  define nxtask_exitstatus(group,pid,status) (group)->tg_exitcode = (status);

#endif /* CONFIG_SCHED_CHILD_STATUS */

/****************************************************************************
 * Name: nxtask_groupexit
 *
 * Description:
 *   Mark that the final thread of a child task group as exited.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_CHILD_STATUS
static inline void nxtask_groupexit(FAR struct task_group_s *group,
                                    pid_t pid)
{
  FAR struct child_status_s *child;

  /* Check if the parent task group has suppressed retention of child exit
   * status information.
   */

  if ((atomic_read(&group->tg_flags) & GROUP_FLAG_NOCLDWAIT) == 0)
    {
      /* No.. Find the exit status entry for this task in the parent TCB */

      child = group_find_child(group, pid);
      if (child)
        {
          /* Mark that all members of the child task group has exited */

          child->ch_flags |= CHILD_FLAG_EXITED;
        }
    }
}

#else

#  define nxtask_groupexit(group, pid)

#endif /* CONFIG_SCHED_CHILD_STATUS */

/****************************************************************************
 * Name: nxtask_sigchild
 *
 * Description:
 *   Send the SIGCHLD signal to the parent thread
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_HAVE_PARENT
#ifdef HAVE_GROUP_MEMBERS
static inline void nxtask_sigchild(pid_t ppid, FAR struct tcb_s *ctcb,
                                   int status)
{
  FAR struct tcb_s *ptcb = nxsched_get_tcb(ppid);
  FAR struct task_group_s *chgrp = ctcb->group;
  FAR struct task_group_s *pgrp;

  DEBUGASSERT(chgrp);

  /* Get the parent task group.  It is possible that all of the members of
   * the parent task group have exited.  This would not be an error.  In
   * this case, the child task group has been orphaned.
   */

  if (!ptcb)
    {
      /* Set the task group ID to an invalid group ID.  The dead parent
       * task group ID could get reused some time in the future.
       */

      chgrp->tg_ppid = INVALID_PROCESS_ID;
    }
  else
    {
      pgrp = ptcb->group;
      DEBUGASSERT(pgrp);

      /* Save the exit status now if this is the main thread of the task
       * group that is exiting. Only the exiting main task of a task group
       * carries interpretable exit Check if this is the main task that
       * is exiting.
       */

#ifndef CONFIG_DISABLE_PTHREAD
      if ((atomic_read(&ctcb->flags) & TCB_FLAG_TTYPE_MASK) !=
          TCB_FLAG_TTYPE_PTHREAD)
#endif
        {
          nxtask_exitstatus(pgrp, chgrp->tg_pid, status);
        }

      nxsched_put_tcb(ptcb);
    }
}

/****************************************************************************
 * Name: nxtask_groupexit_notify
 *
 * Description:
 *   Mark the child task group as exited in the parent and send SIGCHLD.
 *   Must be called exactly once, by the member that group_leave() reported
 *   as the last one to leave the group.
 *
 ****************************************************************************/

static void nxtask_groupexit_notify(FAR struct task_group_s *chgrp)
{
  FAR struct task_group_s *pgrp;
  FAR struct tcb_s *ptcb;
  irqstate_t flags;
  siginfo_t info;

  /* The last-member decision must be made atomically with the removal
   * from tg_members (in group_leave()).  Deciding it earlier with
   * sq_is_singular() races: two exiting members can each see the other
   * still present, and SIGCHLD is then never sent.
   */

  flags = enter_critical_section();
  sched_lock();

  ptcb = nxsched_get_tcb(chgrp->tg_ppid);
  if (ptcb != NULL)
    {
      pgrp = ptcb->group;
      DEBUGASSERT(pgrp);

      nxtask_groupexit(pgrp, chgrp->tg_pid);

      /* Create the siginfo structure.  We don't actually know the cause.
       * That is a bug. Let's just say that the child task just exited
       * for now.
       */

      memset(&info, 0, sizeof(info));

      info.si_signo           = SIGCHLD;
      info.si_code            = CLD_EXITED;
      info.si_errno           = OK;
      info.si_value.sival_ptr = NULL;
      info.si_pid             = chgrp->tg_pid;
      info.si_status          = pgrp->tg_exitcode;

      /* Send the signal to one thread in the group */

      group_signal(pgrp, &info);
      nxsched_put_tcb(ptcb);
    }

  sched_unlock();
  leave_critical_section(flags);
}

#else /* HAVE_GROUP_MEMBERS */

static inline void nxtask_sigchild(FAR struct tcb_s *ptcb,
                                   FAR struct tcb_s *ctcb, int status)
{
  siginfo_t info;

  /* If task groups are not supported then we will report SIGCHLD when the
   * task exits.  Unfortunately, there could still be threads in the group
   * that are still running.
   */

#ifndef CONFIG_DISABLE_PTHREAD
  if ((atomic_read(&ctcb->flags) & TCB_FLAG_TTYPE_MASK) !=
      TCB_FLAG_TTYPE_PTHREAD)
#endif
    {
#ifdef CONFIG_SCHED_CHILD_STATUS
      /* Save the exit status now of the main thread */

      nxtask_exitstatus(ptcb->group, ctcb->group->tg_pid, status);

      /* Mark the group child status as exited */

      nxtask_groupexit(ptcb->group, ctcb->group->tg_pid);

#else /* CONFIG_SCHED_CHILD_STATUS */
      /* Exit status is not retained.  Just decrement the number of
       * children from this parent.
       */

      DEBUGASSERT(ptcb->group != NULL &&
                  atomic_read(&ptcb->group->tg_nchildren) > 0);
      atomic_sub(&ptcb->group->tg_nchildren, 1);

#endif /* CONFIG_SCHED_CHILD_STATUS */

      /* Create the siginfo structure.  We don't actually know the cause.
       * That is a bug. Let's just say that the child task just exited
       * for now.
       */

      memset(&info, 0, sizeof(info));

      info.si_signo           = SIGCHLD;
      info.si_code            = CLD_EXITED;
      info.si_errno           = OK;
      info.si_value.sival_ptr = NULL;
      info.si_pid             = ctcb->group->tg_pid;
      info.si_status          = status;

      /* Send the signal.  We need to use this internal interface so that we
       * can provide the correct si_code value with the signal.
       */

      nxsig_tcbdispatch(ptcb, &info, true);
    }
}

#endif /* HAVE_GROUP_MEMBERS */
#else /* CONFIG_SCHED_HAVE_PARENT */

#  define nxtask_sigchild(x,ctcb,status)

#endif /* CONFIG_SCHED_HAVE_PARENT */

/****************************************************************************
 * Name: nxtask_signalparent
 *
 * Description:
 *   Send the SIGCHLD signal to the parent task group
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_HAVE_PARENT
static inline void nxtask_signalparent(FAR struct tcb_s *ctcb, int status)
{
#ifdef HAVE_GROUP_MEMBERS
  DEBUGASSERT(ctcb && ctcb->group);

  /* Send SIGCHLD to all members of the parent's task group */

  nxtask_sigchild(ctcb->group->tg_ppid, ctcb, status);
#else
  FAR struct tcb_s *ptcb;

  /* Get the TCB of the receiving, parent task.  We do this early to
   * handle multiple calls to nxtask_signalparent.
   */

  ptcb = nxsched_get_tcb(ctcb->group->tg_ppid);
  if (ptcb)
    {
      /* Send SIGCHLD to all members of the parent's task group.  NOTE that
       * the SIGCHLD signal is only sent once either (1) if this is the final
       * thread of the task group that is exiting (HAVE_GROUP_MEMBERS) or (2)
       * if the main thread of the group is exiting (!HAVE_GROUP_MEMBERS).
       */

      nxtask_sigchild(ptcb, ctcb, status);
      nxsched_put_tcb(ptcb);
    }
#endif
}
#else
#  define nxtask_signalparent(ctcb,status)
#endif

/****************************************************************************
 * Name: nxtask_saveexitstatus
 *
 * Description:
 *   Record the exit status for a task waiting in waitpid()
 *
 ****************************************************************************/

#if defined(CONFIG_SCHED_WAITPID) && !defined(CONFIG_SCHED_HAVE_PARENT)
static inline void nxtask_saveexitstatus(FAR struct tcb_s *tcb,
                                            int status)
{
  FAR struct task_group_s *group = tcb->group;
  irqstate_t flags;

  flags = spin_lock_irqsave_nopreempt(&group->tg_lock);

  /* Only tasks (and kernel threads) return valid status.  tg_statloc is
   * not nullified here, so no other task can register for the status
   * before the waiters are woken.
   */

#ifndef CONFIG_DISABLE_PTHREAD
  if ((atomic_read(&tcb->flags) & TCB_FLAG_TTYPE_MASK) !=
      TCB_FLAG_TTYPE_PTHREAD)
#endif
    {
      if (group->tg_statloc != NULL)
        {
          *group->tg_statloc = status << 8;
        }
    }

  spin_unlock_irqrestore_nopreempt(&group->tg_lock, flags);
}

/****************************************************************************
 * Name: nxtask_exitwakeup
 *
 * Description:
 *   Wakeup any tasks waiting for this task group to exit
 *
 ****************************************************************************/

static inline void nxtask_exitwakeup(FAR struct task_group_s *group)
{
  irqstate_t flags;
  int nwaiters;

  flags = spin_lock_irqsave_nopreempt(&group->tg_lock);

  group->tg_statloc   = NULL;
  group->tg_waitflags = 0;
  nwaiters = group->tg_nwaiters;

  while (nwaiters > 0)
    {
      nwaiters--;
      nxsem_post(&group->tg_exitsem);
    }

  spin_unlock_irqrestore_nopreempt(&group->tg_lock, flags);
}
#else
#  define nxtask_saveexitstatus(tcb, status)
#  define nxtask_exitwakeup(group)
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxtask_exithook
 *
 * Description:
 *   This function implements some of the internal logic of exit() and
 *   task_delete().  This function performs some clean-up and other actions
 *   required when a task exits:
 *
 *   - All open streams are flushed and closed.
 *   - All functions registered with atexit() and on_exit() are called, in
 *     the reverse order of their registration.
 *
 *   When called from exit(), the tcb still resides at the head of the ready-
 *   to-run list.  The following logic is safe because we will not be
 *   returning from the exit() call.
 *
 *   When called from nxtask_terminate() we are operating on a different
 *   thread; on the thread that called task_delete().  In this case,
 *   task_delete will have already removed the tcb from the ready-to-run
 *   list to prevent any further action on this task.
 *
 ****************************************************************************/

void nxtask_exithook(FAR struct tcb_s *tcb, int status)
{
  irqstate_t flags;
#ifdef CONFIG_SCHED_DUMP_LEAK
  struct mm_memdump_s dump =
  {
    tcb->pid,
#  ifdef CONFIG_MM_RECORD_SEQNO
    0,
    ULONG_MAX
#  endif
  };
#endif

#ifndef CONFIG_DISABLE_POSIX_TIMERS
  /* Release any timers that the task might hold.  We do this
   * before release the PID because it may still be trying to
   * deliver signals.
   */

  timer_deleteall(tcb);
#endif

  /* The task is being deleted. Cancel in pending timeout events. */

  tcb_timer_cancel_sync(tcb);

  flags = enter_critical_section();

  /* Under certain conditions, nxtask_exithook() can be called multiple
   * times.  A bit in the TCB was set the first time this function was
   * called.  If that bit is set, then just exit doing nothing more..
   */

  DEBUGASSERT((atomic_read(&tcb->flags) & TCB_FLAG_EXIT_PROCESSING) != 0);

  nxsched_dumponexit();

  /* If the task was terminated by another task, it may be in an unknown
   * state.  Make some feeble effort to recover the state.
   */

  nxtask_recover(tcb);

#ifdef CONFIG_PERF_EVENTS
  perf_event_task_exit(tcb);
#endif

  /* Disable the scheduling function to prevent other tasks from
   * being deleted after they are awakened
   */

  sched_lock();

  /* Send the SIGCHLD signal to the parent task group */

  nxtask_signalparent(tcb, status);

  /* Record the exit status for waitpid(); the waiters are woken only
   * after the group has been left and its files closed.
   */

  nxtask_saveexitstatus(tcb, status);

  sched_unlock();

  /* Deallocate anything left in the TCB's queues */

  nxsig_cleanup(tcb); /* Deallocate Signal lists */

#ifdef CONFIG_SCHED_DUMP_LEAK
  if ((atomic_read(&tcb->flags) & TCB_FLAG_TTYPE_MASK) ==
      TCB_FLAG_TTYPE_KERNEL)
    {
      kmm_memdump(&dump);
    }
  else
    {
      umm_memdump(&dump);
    }
#endif

  leave_critical_section(flags);

  /* Cancel pending AIO before the task's stack is freed, so the worker
   * thread does not dereference a stale aiocb after this task is gone.
   * aio_cleanup() also waits for any operation already running on the
   * worker thread.
   */

  aio_cleanup(tcb->pid);

  /* Leave the task group.  Perhaps discarding any un-reaped child
   * status (no zombies here!)
   */

  /* group_leave() decides "last" under tg_lock, so exactly one exiting
   * member notifies, and only after the files are closed.
   */

  if (group_leave(tcb))
    {
#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(HAVE_GROUP_MEMBERS)
      nxtask_groupexit_notify(tcb->group);
#else
      nxtask_exitwakeup(tcb->group);
#endif
    }

  /* Release the task's PID sequence should align with
   * nx_pthread_exit, with in critical_section and after exit hook.
   */

  nxsched_release_pid(tcb->pid);
}
