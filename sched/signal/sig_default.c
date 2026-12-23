/****************************************************************************
 * sched/signal/sig_default.c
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

#include <sys/wait.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <assert.h>

#include <nuttx/pthread.h>
#include <nuttx/sched.h>
#include <nuttx/spinlock.h>
#include <nuttx/signal.h>
#include <nuttx/tls.h>
#include <nuttx/cancelpt.h>

#include "group/group.h"
#include "sched/sched.h"
#include "task/task.h"
#include "signal/signal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_SIG_SIGUSR1_ACTION) || defined(CONFIG_SIG_SIGUSR2_ACTION) || \
    defined(CONFIG_SIG_SIGALRM_ACTION) || defined(CONFIG_SIG_SIGPOLL_ACTION) || \
    defined(CONFIG_SIG_SIGKILL_ACTION) || defined(CONFIG_SIG_SIGPIPE_ACTION) || \
    defined(CONFIG_SIG_SIGPROF_ACTION)
#  define HAVE_NXSIG_ABNORMAL_TERMINANTION 1
#endif

#if defined(CONFIG_SIG_SIGSTOP_ACTION) || defined(CONFIG_SIG_SIGURG_ACTION)
#  define HAVE_NXSIG_NULL_ACTION 1
#endif

/* Bit definitions for the struct nxsig_defaction_s 'flags' field */

#define SIG_FLAG_NOCATCH (1 << 0)  /* Signal cannot be caught or ignored */

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* This type provides the default action associated with a signal */

struct nxsig_defaction_s
{
  uint8_t       signo;   /* Signal number.  Range 1..MAX_SIGNO */
  uint8_t       flags;   /* See SIG_FLAG_ definitions */
  _sa_handler_t action;  /* Default signal action */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* Default actions */

#ifdef HAVE_NXSIG_ABNORMAL_TERMINANTION
static void nxsig_abnormal_termination(int signo);
#endif
#ifdef HAVE_NXSIG_NULL_ACTION
static void nxsig_null_action(int signo);
#endif
#ifdef CONFIG_SIG_SIGSTOP_ACTION
static void nxsig_stop_task(int signo);
#endif

/* Helpers */

static _sa_handler_t nxsig_default_action(int signo);
static void nxsig_setup_default_action(FAR struct task_group_s *group,
                                       FAR const struct nxsig_defaction_s *
                                           info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* NOTE:  Default actions are not currently supported for very many signals.
 * However, this array is set up to support an indefinite number of default
 * signal actions.
 */

/* This table is used to make the default action for a signal to the correct
 * signal handler.  Signals whose default action is be ignored do not need
 * to be in this table (e.g., SIGCHLD).
 */

static const struct nxsig_defaction_s g_defactions[] =
{
#ifdef CONFIG_SIG_SIGKILL_ACTION
  { SIGHUP,    0,                nxsig_abnormal_termination },
  { SIGINT,    0,                nxsig_abnormal_termination },
  { SIGQUIT,   0,                nxsig_abnormal_termination },
  { SIGILL,    0,                nxsig_abnormal_termination },
  { SIGTRAP,   0,                nxsig_abnormal_termination },
  { SIGABRT,   0,                nxsig_abnormal_termination },
  { SIGBUS,    0,                nxsig_abnormal_termination },
  { SIGFPE,    0,                nxsig_abnormal_termination },
  { SIGKILL,   SIG_FLAG_NOCATCH, nxsig_abnormal_termination },
  { SIGSEGV,   0,                nxsig_abnormal_termination },
  { SIGTERM,   0,                nxsig_abnormal_termination },
  { SIGXCPU,   0,                nxsig_abnormal_termination },
  { SIGXFSZ,   0,                nxsig_abnormal_termination },
  { SIGSYS,    0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGUSR1_ACTION
  { SIGUSR1,   0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGUSR2_ACTION
  { SIGUSR2,   0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGPIPE_ACTION
  { SIGPIPE,   0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGALRM_ACTION
  { SIGALRM,   0,                nxsig_abnormal_termination },
  { SIGVTALRM, 0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGSTOP_ACTION
  { SIGCONT,   0,                nxsig_null_action },
  { SIGSTOP,   SIG_FLAG_NOCATCH, nxsig_stop_task },
  { SIGTSTP,   0,                nxsig_stop_task },
  { SIGTTIN,   0,                nxsig_stop_task },
  { SIGTTOU,   0,                nxsig_stop_task },
#endif
#ifdef CONFIG_SIG_SIGPROF_ACTION
  { SIGPROF,   0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGPOLL_ACTION
  { SIGPOLL,   0,                nxsig_abnormal_termination },
#endif
#ifdef CONFIG_SIG_SIGURG_ACTION
  { SIGURG,    0,                nxsig_null_action },
#endif
};

#define NACTIONS (sizeof(g_defactions) / sizeof(struct nxsig_defaction_s))

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* TODO:  Take into account pthread-specific signal behaviors */

/* Default Actions:
 *
 * - Abnormal termination of the process. The process is terminated with
 *   all the consequences of _exit() except that the status made available
 *   to wait() and waitpid() indicates abnormal termination by the
 *   specified signal.
 * - Abnormal termination of the process. Additionally with the XSI
 *   extension, implementation-defined abnormal termination actions, such
 *   as creation of a core file, may occur.
 * - Ignore the signal.
 * - Stop the process.
 * - Continue the process, if it is stopped; otherwise, ignore the signal.
 */

/****************************************************************************
 * Name: nxsig_null_action
 *
 * Description:
 *   The do-nothing default signal action handler.
 *
 * Input Parameters:
 *   Standard signal handler parameters
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef HAVE_NXSIG_NULL_ACTION
static void nxsig_null_action(int signo)
{
}
#endif

/****************************************************************************
 * Name: nxsig_abnormal_termination
 *
 * Description:
 *   This is the handler for the abnormal termination default action.
 *
 * Input Parameters:
 *   Standard signal handler parameters
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef HAVE_NXSIG_ABNORMAL_TERMINANTION
static void nxsig_abnormal_termination(int signo)
{
  FAR struct tcb_s *rtcb = this_task();

  /* Careful:  In the multi-threaded task, the signal may be handled on a
   * child pthread.
   */

#ifdef HAVE_GROUP_MEMBERS
  /* Kill all of the children of the task.  This will not kill the currently
   * running task/pthread (this_task).  It will kill the main thread of the
   * task group if this_task is a pthread.  Cancel them at once, as for a
   * fatal exception: a thread can block or catch SIGTERM.
   */

  atomic_or(&rtcb->shared_flags, TCB_FLAG_FORCED_CANCEL);
  group_kill_children(rtcb);
#endif

  if ((atomic_read(&rtcb->shared_flags) & TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      /* If we are already in the process of terminating, then we should
       * not be here.  We should have already exited.
       */

      return;
    }

#if defined(CONFIG_CANCELLATION_POINTS) && defined(CONFIG_BUILD_FLAT)
  /* The kernel must not run the cleanup handlers of the thread here:
   * termination by a signal is as by _exit().  But the function that
   * the signal interrupted must still unwind: the teardown at its
   * exit releases what the wait holds (a poll() drops the references
   * of its descriptors, an accept() that of the listening socket).
   * Defer the termination to the exit of the cancellation point that
   * the thread is inside of, be it a pthread or a task: the wake of
   * the signal makes the wait return, and leave_cancellation_point()
   * ends the thread there.  The wake is ECANCELED when the wait
   * retries on EINTR, so that it unwinds instead of blocking again
   * (see nxsig_tcbdispatch()).
   *
   * Flat only: in the protected and kernel builds the default action
   * runs at the return-to-user boundary, after the kernel side of the
   * wait unwound, so there is nothing to defer there.  The deferral
   * also relies on libc code of the thread reading its own TLS, which
   * the kernel copy of this handler cannot reach otherwise.
   *
   * The update of tl_cpstate must not race with nxnotify_cancellation()
   * writing the same byte on another CPU: both are read-modify-writes
   * on the flags of the same thread.
   */

  if (tls_get_info()->tl_cpcount > 0)
    {
      irqstate_t flags = enter_critical_section();

      tls_get_info()->tl_cpstate |= CANCEL_FLAG_TERM_PENDING;
      leave_critical_section(flags);
      return;
    }
#endif

#ifndef CONFIG_DISABLE_PTHREAD
  /* Check if the currently running task is actually a pthread */

  if ((rtcb->flags & TCB_FLAG_TTYPE_MASK) == TCB_FLAG_TTYPE_PTHREAD)
    {
      /* Exit the final thread of the task group.
       *
       * REVISIT:  This will not work if HAVE_GROUP_MEMBERS is not set.
       */

      nx_pthread_exit(NULL);
    }
  else
#endif
    {
      UNUSED(rtcb);

      /* Exit to terminate the task. */

      _exit(EXIT_FAILURE);
    }
}
#endif

/****************************************************************************
 * Name: nxsig_stop_task
 *
 * Description:
 *   This is the handler for the stop default action.
 *
 * Input Parameters:
 *   Standard signal handler parameters
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#ifdef CONFIG_SIG_SIGSTOP_ACTION
static void nxsig_stop_task(int signo)
{
  FAR struct tcb_s *rtcb = this_task();
#if defined(CONFIG_SCHED_WAITPID) || defined(CONFIG_SCHED_HAVE_PARENT)
  FAR struct task_group_s *group;

  DEBUGASSERT(rtcb != NULL && rtcb->group != NULL);
  group = rtcb->group;
#endif

#ifdef CONFIG_SCHED_PROCESS_GROUPS
  /* A process in an orphaned process group does not stop for SIGTSTP,
   * SIGTTIN or SIGTTOU at the default action (POSIX): no process of its
   * session can continue it.  The signal is discarded.  SIGSTOP still
   * stops it.
   */

  if (signo != SIGSTOP && group_pgrp_orphaned(group->tg_pgid))
    {
      return;
    }
#endif

  /* Careful:  In the multi-threaded task, the signal may be handled on a
   * child pthread.
   */

#ifdef HAVE_GROUP_MEMBERS
  /* Suspend all of the children of the task.  This will not suspend the
   * currently running task/pthread (this_task).  It will suspend the
   * main thread of the task group if this_task is a pthread.
   */

  group_suspend_children(rtcb);
#endif

  /* Lock the scheduler so this thread is not preempted until after we
   * call nxsched_suspend().
   */

  sched_lock();

#ifdef CONFIG_SCHED_HAVE_PARENT
  /* Tell the parent that the process stopped: SIGCHLD with CLD_STOPPED,
   * and waitpid() with WUNTRACED.  SIGCONT tells it that the process
   * continued (nxsig_tcbdispatch()).
   */

  nxsig_notify_parent(group->tg_pid, CLD_STOPPED, signo);
#endif

#if defined(CONFIG_SCHED_WAITPID) && !defined(CONFIG_SCHED_HAVE_PARENT)
  /* Notify via waitpid if any parent is waiting for this task to EXIT
   * or STOP.  This action is only performed if WUNTRACED is set in the
   * waitpid flags.
   */

  if ((group->tg_waitflags & WUNTRACED) != 0)
    {
      int semvalue;

      /* Return the status of a stopped process (WIFSTOPPED()) */

      if (group->tg_statloc != NULL)
        {
          *group->tg_statloc = WAIT_STOPPED(signo);
          group->tg_statloc = NULL;
        }

      /* tg_waitflags == 0 means that the flags are available to another
       * caller of waitpid().
       */

      group->tg_waitflags = 0;

      /* Wakeup any tasks waiting for this task to exit or stop. */

      nxsem_get_value(&group->tg_exitsem, &semvalue);
      while (semvalue < 0)
        {
          /* Wake up the thread */

          nxsem_post(&group->tg_exitsem);
          nxsem_get_value(&group->tg_exitsem, &semvalue);
        }
    }
#endif

  /* Then, finally, suspend this the final thread of the task group */

  nxsched_suspend(rtcb);
  sched_unlock();
}
#endif

/****************************************************************************
 * Name: nxsig_default_action
 *
 * Description:
 *   Look up the default action associated with this signal
 *
 * Input Parameters:
 *   signo - The signal number to use in the query
 *
 * Returned Value:
 *   The default handler associated with this signal
 *
 ****************************************************************************/

static _sa_handler_t nxsig_default_action(int signo)
{
  int i;

  /* Search the default action table for the entry associated with this
   * signal.
   */

  for (i = 0; i < NACTIONS; i++)
    {
      if (g_defactions[i].signo == signo)
        {
          return g_defactions[i].action;
        }
    }

  /* No default action */

  return SIG_IGN;
}

/****************************************************************************
 * Name: nxsig_action_terminates
 *
 * Description:
 *   Check whether a signal handler that the dispatch queued for a task is
 *   the default action that terminates it.  A wait that the interrupted
 *   cancellation point retries on EINTR (pthread_cond_wait() and
 *   pthread_join() block in nxsem_*wait_uninterruptible()) must be woken
 *   with ECANCELED for that action, or the task blocks again and never
 *   unwinds to where the deferred termination ends it.
 *
 *   The caller passes the handler that it queued: the decision must not
 *   read the signal action a second time, the action can change between
 *   the reads and its node can even go away.
 *
 * Input Parameters:
 *   handler - The handler that nxsig_queue_action() queued, NULL for none
 *
 * Returned Value:
 *   true if the handler terminates the task
 *
 ****************************************************************************/

#if defined(CONFIG_SIG_DEFAULT) && defined(CONFIG_CANCELLATION_POINTS)
bool nxsig_action_terminates(_sa_handler_t handler)
{
#ifdef HAVE_NXSIG_ABNORMAL_TERMINANTION
  return handler == nxsig_abnormal_termination;
#else
  /* No terminating default action can be installed. */

  return false;
#endif
}
#endif

/****************************************************************************
 * Name: nxsig_setup_default_action
 *
 * Description:
 *   Setup the default action for a signal.
 *
 *   This function is called early in task setup, prior to the creation of
 *   any pthreads so we should have exclusive access to the group structure.
 *
 * Input Parameters:
 *   group  - The group that the task belongs in.
 *   action - The new default signal action
 *   signo  - The signal that will produce this default action
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void nxsig_setup_default_action(FAR struct task_group_s *group,
                                       FAR const struct nxsig_defaction_s *
                                           info)
{
  /* Get the address of the handler for this signals default action. */

  if (info->action != SIG_IGN)
    {
      struct sigaction sa;

      /* Attach the signal handler.
       *
       * NOTE: nxsig_action will call nxsig_default(tcb, action, false).
       * Don't be surprised.
       */

      memset(&sa, 0, sizeof(sa));
      sa.sa_handler = info->action;
      sa.sa_flags   = SA_SIGINFO;
      nxsig_action(info->signo, &sa, NULL, true);

      /* Indicate that the default signal handler has been attached */

      nxsig_addset(&group->tg_sigdefault, (int)info->signo);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_isdefault
 *
 * Description:
 *   Return true if the specified signal is set to the default action.
 *
 * Input Parameters:
 *   tcb   - Identifies the thread associated with the default handler
 *   signo - The signal number to be queried
 *
 * Returned Value:
 *   Zero (OK) is returned on success; A negated errno value is returned
 *   on failure.
 *
 ****************************************************************************/

bool nxsig_isdefault(FAR struct tcb_s *tcb, int signo)
{
  FAR struct task_group_s *group;
  int ret;

  DEBUGASSERT(tcb != NULL && tcb->group != NULL && GOOD_SIGNO(signo));
  group = tcb->group;

  /* Return true if the signo is marked as using the default action.  Return
   * false in all other cases.
   */

  ret = nxsig_ismember(&group->tg_sigdefault, signo);
  return ret < 0 ? false : (bool)ret;
}

/****************************************************************************
 * Name: nxsig_iscatchable
 *
 * Description:
 *   Return true if the specified signal can be caught or ignored.
 *
 * Input Parameters:
 *   signo - The signal number to be queried
 *
 * Returned Value:
 *   Zero (OK) is returned on success; A negated errno value is returned
 *   on failure.
 *
 ****************************************************************************/

bool nxsig_iscatchable(int signo)
{
  int i;

  /* Search the default action table for the entry associated with this
   * signal.
   */

  for (i = 0; i < NACTIONS; i++)
    {
      if (g_defactions[i].signo == signo)
        {
          return (g_defactions[i].flags & SIG_FLAG_NOCATCH) == 0;
        }
    }

  /* If it is not in the table, then it is catchable */

  return true;
}

/****************************************************************************
 * Name: nxsig_default
 *
 * Description:
 *   If 'defaction' is true, then return the default signal handler action
 *   for the specified signal and mark that the default signal handler is
 *   in place (it is not yet).
 *
 *   If 'defaction' is false, then mark that the default signal handler is
 *   NOT in place and return SIG_IGN.
 *
 *   This function is called form sigaction() to handle actions = SIG_DFL.
 *
 * Input Parameters:
 *   tcb       - Identifies the thread associated with the default handler
 *   signo     - The signal number whose behavior will be modified.
 *   defaction - True: the default action is in place
 *
 * Returned Value:
 *   The address of the default signal action handler is returned on success.
 *   SIG_IGN is returned if there is no default action.
 *
 ****************************************************************************/

_sa_handler_t nxsig_default(FAR struct tcb_s *tcb, int signo, bool defaction)
{
  FAR struct task_group_s *group;
  _sa_handler_t handler = SIG_IGN;
  irqstate_t flags;

  DEBUGASSERT(tcb != NULL && tcb->group != NULL);
  group = tcb->group;

  /* Are we setting or unsetting the default action? */

  if (defaction)
    {
      /* We are setting the default action.  Look up the default action
       * associated with signo.
       */

      handler = nxsig_default_action(signo);

      /* The signal is at its default action, also when that action is to
       * ignore it.  NOTE that nxsig_addset() is not atomic (but neither is
       * sigaction()).
       */

      flags = spin_lock_irqsave(&group->tg_lock);
      nxsig_addset(&group->tg_sigdefault, signo);
      spin_unlock_irqrestore(&group->tg_lock, flags);
    }
  else
    {
      /* We are unsetting the default action. NOTE that nxsig_delset() is not
       * atomic (but neither is sigaction()).
       */

      flags = spin_lock_irqsave(&group->tg_lock);
      nxsig_delset(&group->tg_sigdefault, signo);
      spin_unlock_irqrestore(&group->tg_lock, flags);
    }

  return handler;
}

/****************************************************************************
 * Name: nxsig_default_initialize
 *
 * Description:
 *   Set all signals to their default action.  This is called from
 *   nxtask_start() to configure the newly started task.
 *
 * Input Parameters:
 *   tcb - Identifies the thread associated with the default handlers
 *
 * Returned Value:
 *   Zero (OK) is returned on success; A negated errno value is returned
 *   on failure.
 *
 ****************************************************************************/

int nxsig_default_initialize(FAR struct tcb_s *tcb)
{
  FAR struct task_group_s *group;
  int i;

  DEBUGASSERT(tcb != NULL && tcb->group != NULL);
  group = tcb->group;

  /* All signals start at their default action */

  sigfillset(&group->tg_sigdefault);

  /* Setup the default action for each signal in g_defactions[] */

  for (i = 0; i < NACTIONS; i++)
    {
      nxsig_setup_default_action(group, &g_defactions[i]);
    }

  return OK;
}

/****************************************************************************
 * Name: nxsig_notify_parent
 *
 * Description:
 *   Tell the parent of a process that the process stopped (CLD_STOPPED) or
 *   continued (CLD_CONTINUED).  The child status of the parent keeps the
 *   event for waitpid() and waitid(), and the parent gets SIGCHLD.  If the
 *   SIGCHLD action of the parent has SA_NOCLDSTOP, the parent gets no
 *   SIGCHLD, but its threads that wait in waitpid() or waitid() wake up.
 *   CLD_STOPPED also sets GROUP_FLAG_STOPPED of the process.
 *
 * Input Parameters:
 *   pid   - The process ID of the child
 *   code  - CLD_STOPPED or CLD_CONTINUED
 *   signo - The signal that stopped the child, or SIGCONT
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Not called from a critical section: the SIGCHLD handler of the calling
 *   thread can run before the function returns.
 *
 ****************************************************************************/

#if defined(CONFIG_SIG_SIGSTOP_ACTION) && defined(CONFIG_SCHED_HAVE_PARENT)
void nxsig_notify_parent(pid_t pid, int code, int signo)
{
  FAR struct task_group_s *chgrp;
  FAR struct task_group_s *pgrp = NULL;
#ifdef CONFIG_SCHED_CHILD_STATUS
  FAR struct child_status_s *child;
#endif
#ifdef CONFIG_ENABLE_ALL_SIGNALS
  FAR sigactq_t *sigact;
#endif
  bool nocldstop = false;
  irqstate_t flags;
  siginfo_t info;
  pid_t ppid = INVALID_PROCESS_ID;

  flags = enter_critical_section();

  chgrp = task_getgroup(pid);
  if (chgrp != NULL)
    {
      /* SIGCONT reports only the continue of a stopped process */

      if (code == CLD_STOPPED)
        {
          chgrp->tg_flags |= GROUP_FLAG_STOPPED;
        }

      ppid = chgrp->tg_ppid;
      pgrp = task_getgroup(ppid);
    }

  if (pgrp == NULL)
    {
      /* The process ended, or it has no parent */

      leave_critical_section(flags);
      return;
    }

#ifdef CONFIG_SCHED_CHILD_STATUS
  /* Keep the event for waitpid() and waitid().  It replaces an event of
   * the other type that was not reported.
   */

  child = group_find_child(pgrp, pid);
  if (child != NULL)
    {
      child->ch_flags &= ~(CHILD_FLAG_STOPPED | CHILD_FLAG_CONTINUED);
      if (code == CLD_STOPPED)
        {
          child->ch_flags  |= CHILD_FLAG_STOPPED;
          child->ch_stopsig = signo;
        }
      else
        {
          child->ch_flags  |= CHILD_FLAG_CONTINUED;
        }
    }
#endif

  memset(&info, 0, sizeof(info));
  info.si_signo           = SIGCHLD;
  info.si_code            = code;
  info.si_errno           = OK;
  info.si_value.sival_ptr = NULL;
  info.si_pid             = pid;
#ifdef CONFIG_SCHED_USER_IDENTITY
  info.si_uid             = chgrp->tg_uid;
#else
  info.si_uid             = 0;
#endif
  info.si_status          = signo;

#ifdef CONFIG_ENABLE_ALL_SIGNALS
  sigact    = nxsig_find_action(pgrp, SIGCHLD);
  nocldstop = sigact != NULL && (sigact->act.sa_flags & SA_NOCLDSTOP) != 0;
#endif

  if (nocldstop)
    {
      nxsig_wake_waiters(pgrp, &info);
    }

  leave_critical_section(flags);

  if (!nocldstop)
    {
      nxsig_dispatch(ppid, &info, false, NULL, false);
    }
}
#endif
