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
#include <stdbool.h>
#include <stdlib.h>
#include <unistd.h>
#include <signal.h>
#include <assert.h>
#include <nuttx/debug.h>
#include <errno.h>

#include <string.h>

#include <nuttx/sched.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mm/mm.h>
#include <nuttx/spinlock.h>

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
 * Name: nxtask_lastmember
 *
 * Description:
 *   Mark the exiting thread as counted in its task group, and return true
 *   if every member of the group is counted: the thread is the last one of
 *   the group to exit.
 *
 *   A thread leaves the member list only later, in group_leave().  Two
 *   threads of a group can exit at the same time: on SMP, or when one of
 *   them is switched out before group_leave().  If each one tested only
 *   that it is alone in the member list, each one could see the other, and
 *   the parent would get no SIGCHLD and no exit status.  The mark and the
 *   test are done together under tg_lock, so exactly one thread sees all
 *   of the members marked.
 *
 ****************************************************************************/

#if defined(HAVE_GROUP_MEMBERS) && \
    (defined(CONFIG_SCHED_HAVE_PARENT) || defined(CONFIG_SCHED_WAITPID))
static bool nxtask_lastmember(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group = tcb->group;
  FAR struct tcb_s *mtcb;
  irqstate_t flags;
  bool last = true;

  flags = spin_lock_irqsave(&group->tg_lock);

  tcb->flags |= TCB_FLAG_EXIT_COUNTED;
  sq_for_every_entry(&group->tg_members, mtcb, struct tcb_s, member)
    {
      if ((mtcb->flags & TCB_FLAG_EXIT_COUNTED) == 0)
        {
          last = false;
          break;
        }
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
  return last;
}
#endif

/****************************************************************************
 * Name: nxtask_statuspid
 *
 * Description:
 *   Return the PID that the exit status of the thread is for, or
 *   INVALID_PROCESS_ID if the parent does not get this status.  The parent
 *   gets the status of the main thread, and the status of each thread when
 *   a thread ends the whole group: the main thread can have ended before.
 *
 ****************************************************************************/

#if defined(CONFIG_SCHED_HAVE_PARENT) || defined(CONFIG_SCHED_WAITPID)
static inline pid_t nxtask_statuspid(FAR struct tcb_s *tcb)
{
  if ((tcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_PTHREAD)
    {
      return tcb->pid;
    }

  return (atomic_read(&tcb->group->tg_flags) & GROUP_FLAG_EXITING) != 0 ?
         tcb->group->tg_pid : INVALID_PROCESS_ID;
}
#endif

/****************************************************************************
 * Name: nxtask_exitstatus
 *
 * Description:
 *   Report exit status when main task of a task group exits
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_CHILD_STATUS
static inline void nxtask_exitstatus(FAR struct task_group_s *group,
                                     FAR struct tcb_s *ctcb, int status)
{
  FAR struct child_status_s *child;

  /* Check if the parent task group has suppressed retention of
   * child exit status information.
   */

  if ((atomic_read(&group->tg_flags) & GROUP_FLAG_NOCLDWAIT) == 0)
    {
      /* No.. Find the exit status entry for this task in the parent TCB */

      child = group_find_child(group, nxtask_statuspid(ctcb));
      if (child)
        {
          /* Save the exit status..  For the case of HAVE_GROUP_MEMBERS,
           * the child status will be as exited until the last member
           * of the task group exits.
           */

          child->ch_status = status;
#ifdef CONFIG_SCHED_USER_IDENTITY
          child->ch_uid    = ctcb->group->tg_uid;
#endif
#ifdef CONFIG_SCHED_PROCESS_GROUPS
          /* waitpid() with a process group finds the child after the
           * exit.
           */

          child->ch_pgid   = ctcb->group->tg_pgid;
#endif
        }
    }

  group->tg_exitcode = status;
}
#else

#  define nxtask_exitstatus(group,ctcb,status) (group)->tg_exitcode = (status);

#endif /* CONFIG_SCHED_CHILD_STATUS */

/****************************************************************************
 * Name: nxtask_exitusage
 *
 * Description:
 *   Keep the resource use of an ended process in the child status of its
 *   parent: its own use and the use of its waited-for children.  A wait
 *   for the child gives it (wait4()) and adds it to the waited-for
 *   children of the parent (getrusage()).
 *
 ****************************************************************************/

#if defined(CONFIG_SCHED_CHILD_STATUS) && defined(HAVE_SCHED_RUSAGE)
static void nxtask_exitusage(FAR struct task_group_s *group,
                             FAR struct tcb_s *ctcb)
{
  FAR struct child_status_s *child;

  if ((atomic_read(&group->tg_flags) & GROUP_FLAG_NOCLDWAIT) == 0)
    {
      child = group_find_child(group, ctcb->group->tg_pid);
      if (child)
        {
          nxsched_group_usage(ctcb, &child->ch_usage);
          nxsched_add_usage(&child->ch_usage, &ctcb->group->tg_cusage);
        }
    }
}
#else
#  define nxtask_exitusage(group,ctcb)
#endif

/****************************************************************************
 * Name: nxtask_exitmaxrss
 *
 * Description:
 *   Count the resident set of the process at the exit of its last thread,
 *   for getrusage() and wait4() of the parent.  The other threads of the
 *   process are in exit processing.  Two threads that exit at the same
 *   time can both count, which only repeats the count.
 *
 ****************************************************************************/

#ifdef HAVE_SCHED_MAXRSS
static void nxtask_exitmaxrss(FAR struct tcb_s *tcb)
{
#ifdef HAVE_GROUP_MEMBERS
  FAR struct task_group_s *group = tcb->group;
  FAR struct tcb_s *mtcb;
  irqstate_t flags;
  bool last = true;

  if (group == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&group->tg_lock);
  sq_for_every_entry(&group->tg_members, mtcb, struct tcb_s, member)
    {
      if (mtcb != tcb && (atomic_read(&mtcb->shared_flags) &
                          TCB_FLAG_EXIT_PROCESSING) == 0)
        {
          last = false;
          break;
        }
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
  if (!last)
    {
      return;
    }
#endif

  nxsched_update_maxrss(tcb);
}
#else
#  define nxtask_exitmaxrss(tcb)
#endif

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

#  define nxtask_groupexit(group,pid)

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
  FAR struct task_group_s *chgrp = ctcb->group;
  FAR struct task_group_s *pgrp;
  siginfo_t info;

  DEBUGASSERT(chgrp);

  /* Get the parent task group.  It is possible that all of the members of
   * the parent task group have exited.  This would not be an error.  In
   * this case, the child task group has been orphaned.
   */

  pgrp = task_getgroup(ppid);
  if (!pgrp)
    {
      /* Set the task group ID to an invalid group ID.  The dead parent
       * task group ID could get reused some time in the future.
       */

      chgrp->tg_ppid = INVALID_PROCESS_ID;
      return;
    }

  /* Save the exit status now if it is the one of the task group */

  if (nxtask_statuspid(ctcb) != INVALID_PROCESS_ID)
    {
      nxtask_exitstatus(pgrp, ctcb, status);
    }

  /* But only the final exiting thread in a task group, whatever it is,
   * should generate SIGCHLD.
   */

  if (nxtask_lastmember(ctcb))
    {
      /* Mark that all of the threads in the task group have exited */

      nxtask_exitusage(pgrp, ctcb);
      nxtask_groupexit(pgrp, chgrp->tg_pid);

      /* Create the siginfo structure.  We don't actually know the cause.
       * That is a bug. Let's just say that the child task just exited
       * for now.
       */

      /* Zero the whole siginfo first: sigaction-queued signals carry a
       * si_user field that only the sigaction queue path assigns, so a
       * stack-garbage si_user here would be memcpy'd into the pending
       * entry and handed back to a wait() consumer.
       */

      memset(&info, 0, sizeof(siginfo_t));
      info.si_signo           = SIGCHLD;
      info.si_code            = CLD_EXITED;
      info.si_errno           = OK;
      info.si_value.sival_ptr = NULL;
      info.si_pid             = chgrp->tg_pid;
#ifdef CONFIG_SCHED_USER_IDENTITY
      info.si_uid             = chgrp->tg_uid;
#else
      info.si_uid             = 0;
#endif
      info.si_status          = pgrp->tg_exitcode;

      /* Send the signal to one thread in the group */

      group_signal(pgrp, &info, NULL, false);
    }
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
  if ((ctcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_PTHREAD)
#endif
    {
#ifdef CONFIG_SCHED_CHILD_STATUS
      /* Save the exit status now of the main thread.  Without group
       * members, the main thread is the last thread of the task group.
       */

      nxtask_exitstatus(ptcb->group, ctcb, status);
      nxtask_exitusage(ptcb->group, ctcb);
      nxtask_groupexit(ptcb->group, ctcb->group->tg_pid);

#else /* CONFIG_SCHED_CHILD_STATUS */
      /* Exit status is not retained.  Just decrement the number of
       * children from this parent.
       */

      irqstate_t flags;

      DEBUGASSERT(ptcb->group != NULL &&
                  atomic_read(&ptcb->group->tg_nchildren) > 0);
      flags = spin_lock_irqsave(&ptcb->group->tg_lock);
      atomic_sub(&ptcb->group->tg_nchildren, 1);
      spin_unlock_irqrestore(&ptcb->group->tg_lock, flags);

#endif /* CONFIG_SCHED_CHILD_STATUS */

      /* Create the siginfo structure.  We don't actually know the cause.
       * That is a bug. Let's just say that the child task just exited
       * for now.
       */

      /* Zero the whole siginfo first: sigaction-queued signals carry a
       * si_user field that only the sigaction queue path assigns, so a
       * stack-garbage si_user here would be memcpy'd into the pending
       * entry and handed back to a wait() consumer.
       */

      memset(&info, 0, sizeof(siginfo_t));
      info.si_signo           = SIGCHLD;
      info.si_code            = CLD_EXITED;
      info.si_errno           = OK;
      info.si_value.sival_ptr = NULL;
      info.si_pid             = ctcb->group->tg_pid;
#ifdef CONFIG_SCHED_USER_IDENTITY
      info.si_uid             = ctcb->group->tg_uid;
#else
      info.si_uid             = 0;
#endif
      info.si_status          = status;

      /* Send the signal.  We need to use this internal interface so that we
       * can provide the correct si_code value with the signal.
       */

      nxsig_tcbdispatch(ptcb, &info, true, NULL, false);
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
  if (ptcb == NULL)
    {
      /* The parent no longer exists... bail */

      return;
    }

  /* Send SIGCHLD to all members of the parent's task group.  NOTE that the
   * SIGCHLD signal is only sent once either (1) if this is the final thread
   * of the task group that is exiting (HAVE_GROUP_MEMBERS) or (2) if the
   * main thread of the group is exiting (!HAVE_GROUP_MEMBERS).
   */

  nxtask_sigchild(ptcb, ctcb, status);
  nxsched_put_tcb(ptcb);
#endif
}
#else
#  define nxtask_signalparent(ctcb,status)
#endif

/****************************************************************************
 * Name: nxtask_exitwakeup
 *
 * Description:
 *   Wakeup any tasks waiting for this task to exit
 *
 ****************************************************************************/

#if defined(CONFIG_SCHED_WAITPID) && !defined(CONFIG_SCHED_HAVE_PARENT)
static inline void nxtask_exitwakeup(FAR struct tcb_s *tcb, int status)
{
  FAR struct task_group_s *group = tcb->group;
  int semvalue;

  /* Have we already left the group? */

  if (group)
    {
      /* Record the exit status of the task group.  The group, however, may
       * still be executing.
       */

      if (nxtask_statuspid(tcb) != INVALID_PROCESS_ID)
        {
          /* Report the exit status.  We do not nullify tg_statloc here
           * because we want to prevent other tasks from registering for
           * the return status.  There is only one task per task group,
           * there for, this logic should execute exactly once in the
           * lifetime of the task group.
           *
           * "If more than one thread is suspended in waitpid() awaiting
           *  termination of the same process, exactly one thread will
           *  return the process status at the time of the target process
           *  termination."
           *
           *  Hmmm.. what do we return to the others?
           */

          if (group->tg_statloc != NULL)
            {
              *group->tg_statloc = status << 8;
            }
        }

      /* Is this the last thread in the group? */

#ifdef HAVE_GROUP_MEMBERS
      if (nxtask_lastmember(tcb))
#endif
        {
          /* Yes.. Wakeup any tasks waiting for this task to exit */

          group->tg_statloc   = NULL;
          group->tg_waitflags = 0;

          nxsem_get_value(&group->tg_exitsem, &semvalue);
          while (semvalue < 0)
            {
              /* Wake up the thread */

              nxsem_post(&group->tg_exitsem);
              nxsem_get_value(&group->tg_exitsem, &semvalue);
            }
        }
    }
}
#else
#  define nxtask_exitwakeup(tcb, status)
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
 * Input Parameters:
 *   tcb        - The TCB of the exiting task or thread
 *   status     - The exit status to report to the parent
 *   exit_state - The task state the task exits from, sampled before the
 *                TCB was removed from its task list (tcb->task_state is
 *                TSTATE_TASK_INVALID then).  It is passed to
 *                nxtask_recover() so that it can tell which wait
 *                bookkeeping has to be unwound.  Callers that
 *                exit on their own behalf pass TSTATE_TASK_RUNNING: they
 *                are the running task and hold no wait bookkeeping.
 *
 ****************************************************************************/

void nxtask_exithook(FAR struct tcb_s *tcb, int status, tstate_t exit_state)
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
  /* Release any timers that the task might hold.  We do this before the
   * PID is released because the timers may still be trying to deliver
   * signals.
   */

  timer_deleteall(tcb);
#endif

  /* The task is being deleted.  Cancel pending timeout events
   * synchronously so that no in-flight timer callback can touch the TCB
   * after it is freed.
   */

  tcb_timer_cancel_sync(tcb);

  /* The resident set of the process at the exit of its last thread */

  nxtask_exitmaxrss(tcb);

  flags = enter_critical_section();

#ifdef HAVE_GROUP_MEMBERS
  /* If a thread ends the whole task group, its status is the exit status,
   * also for the threads that it cancels.
   */

  if ((atomic_read(&tcb->group->tg_flags) & GROUP_FLAG_EXITING) != 0)
    {
      status = tcb->group->tg_endstatus;
    }
#endif

  /* Under certain conditions, nxtask_exithook() can be called multiple
   * times.  A bit in the TCB was set the first time this function was
   * called.  If that bit is set, then just exit doing nothing more..
   */

  DEBUGASSERT((atomic_read(&tcb->shared_flags) &
               TCB_FLAG_EXIT_PROCESSING) != 0);

  nxsched_dumponexit();

  /* The task was terminated by another task while it may have been
   * blocked.  Its state has been kept TSTATE_TASK_INVALID since the
   * removal so that an expired wait timer could not wake it again.  Pass
   * the exit state to nxtask_recover() so that it derives the wait
   * bookkeeping (semaphore/mqueue counts) to unwind from it, while the
   * TCB state stays invalid: while the TCB is in no task list, it must
   * keep failing the wakeup paths' task state checks -- a signal dispatch
   * that passed the TCB_FLAG_EXIT_PROCESSING gate before the kill can
   * still reach nxsig_wakeup_task() after this critical section is left
   * (see nxsig_tcbdispatch()), and it requeues on TSTATE_WAIT_*.  A task
   * exiting on its own behalf is still the linked, running TCB and keeps
   * its state throughout.
   */

  nxtask_recover(tcb, exit_state);

#ifdef CONFIG_PERF_EVENTS
  perf_event_task_exit(tcb);
#endif

  /* Disable the scheduling function to prevent other tasks from
   * being deleted after they are awakened
   */

  sched_lock();

  /* Send the SIGCHLD signal to the parent task group */

  nxtask_signalparent(tcb, status);

  /* Wakeup any tasks waiting for this task to exit */

  nxtask_exitwakeup(tcb, status);

  sched_unlock();

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  /* Release the signals that wait for this thread in the pending list of
   * the group.  No new ones come: the thread is in exit processing.
   */

  nxsig_discard_threadsignals(tcb);
#endif

  /* Cancel pending AIO before the task's stack is freed, so the worker
   * thread does not dereference a stale aiocb after this task is gone.
   */

  aio_cleanup(tcb->pid);

  /* Deallocate anything left in the TCB's queues */

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  nxsig_cleanup(tcb); /* Deallocate Signal lists */
#endif

#ifdef CONFIG_SCHED_DUMP_LEAK
  if ((tcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_KERNEL)
    {
      kmm_memdump(&dump);
    }
  else
    {
      umm_memdump(&dump);
    }
#endif

  leave_critical_section(flags);

  /* Leave the task group.  Perhaps discarding any un-reaped child
   * status (no zombies here!)
   */

  group_leave(tcb);
}
