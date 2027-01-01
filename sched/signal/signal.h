/****************************************************************************
 * sched/signal/signal.h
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

#ifndef __SCHED_SIGNAL_SIGNAL_H
#define __SCHED_SIGNAL_SIGNAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/compiler.h>

#include <stdint.h>
#include <stdbool.h>
#include <sched.h>

#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/kmalloc.h>
#include <nuttx/queue.h>
#include <nuttx/spinlock.h>

#include "task/task.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* These are special values of si_signo that mean that either the wait was
 * awakened with a timeout, or the wait was canceled... not the receipt of a
 * signal.
 */

#define SIG_CANCEL_TIMEOUT 0xfe
#define SIG_WAIT_TIMEOUT   0xff

/* The following definition determines the number of signal structures to
 * allocate in a block
 */

#define NUM_PENDING_ACTIONS      4
#define NUM_SIGNALS_PENDING      4

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* This enumeration identifies the type of signal data allocation */

enum sigalloc_e
{
  SIG_ALLOC_FIXED = 0,  /* pre-allocated; never freed */
  SIG_ALLOC_DYN,        /* dynamically allocated; free when unused */
  SIG_ALLOC_IRQ         /* Preallocated, reserved for interrupt handling */
};

/* The following defines the sigaction queue entry */

struct sigactq
{
  FAR struct sigactq *flink;     /* Forward link */
  struct sigaction act;          /* Sigaction data */
  uint8_t   signo;               /* Signal associated with action */
};
typedef struct sigactq  sigactq_t;

/* The following defines the queue structure within each TCB to hold pending
 * signals received by the task.  These are signals that cannot be processed
 * because:  (1) the task is not waiting for them, or (2) the task has no
 * action associated with the signal.
 */

struct sigpendq
{
  FAR struct sigpendq *flink;    /* Forward link */
  FAR struct tcb_s *tcb;         /* TCB of thread to deliver to */
  FAR const void *source;        /* The POSIX timer of the signal, or NULL */
  siginfo_t info;                /* Signal information */
  uint8_t   type;                /* (Used to manage allocations) */
};
typedef struct sigpendq sigpendq_t;

/* The following defines the queue structure within each TCB to hold queued
 * signal actions that need action by the task
 */

struct sigq_s
{
  FAR struct sigq_s *flink;      /* Forward link */
  union
  {
    void (*sighandler)(int signo, siginfo_t *info, void *context);
  } action;                      /* Signal action */
  sigset_t  mask;                /* Additional signals to mask while the
                                  * the signal-catching function executes */
  FAR const void *source;        /* The POSIX timer of the signal, or NULL */
  siginfo_t info;                /* Signal information */
  uint8_t   type;                /* (Used to manage allocations) */
#ifdef CONFIG_SIG_DEFAULT
  bool      defaction;           /* The default action, not a handler */
#endif
};
typedef struct sigq_s sigq_t;

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* The g_sigactions data structure a pool of pre-allocated signal action
 * structures buffers structures.
 */

#ifdef CONFIG_ENABLE_ALL_SIGNALS
typedef sigactq_t sigaction_prealloc_t[CONFIG_SIG_PREALLOC_ACTIONS];
DECLARE_PER_CPU_BMP(sigaction_prealloc_t, g_sigactions);
#define g_sigactions this_cpu_var_bmp(g_sigactions)
#endif

/* The g_sigfreeaction data structure is a list of available signal action
 * structures.
 */

DECLARE_PER_CPU_BMP(sq_queue_t, g_sigfreeaction);
#define g_sigfreeaction this_cpu_var_bmp(g_sigfreeaction)

/* The g_sigpendingaction data structure is a list of available pending
 * signal action structures.
 */

DECLARE_PER_CPU_BMP(sq_queue_t, g_sigpendingaction);
#define g_sigpendingaction this_cpu_var_bmp(g_sigpendingaction)

/* The g_sigpendingirqaction is a list of available pending signal actions
 * that are reserved for use by interrupt handlers.
 */

DECLARE_PER_CPU_BMP(sq_queue_t, g_sigpendingirqaction);
#define g_sigpendingirqaction this_cpu_var_bmp(g_sigpendingirqaction)

/* The g_sigpendingsignal data structure is a list of available pending
 * signal structures.
 */

DECLARE_PER_CPU_BMP(sq_queue_t, g_sigpendingsignal);
#define g_sigpendingsignal this_cpu_var_bmp(g_sigpendingsignal)

/* The g_sigpendingirqsignal data structure is a list of available pending
 * signal structures that are reserved for use by interrupt handlers.
 */

DECLARE_PER_CPU_BMP(sq_queue_t, g_sigpendingirqsignal);
#define g_sigpendingirqsignal this_cpu_var_bmp(g_sigpendingirqsignal)

DECLARE_PER_CPU_BMP(spinlock_t, g_sigspinlock);
#define g_sigspinlock this_cpu_var_bmp(g_sigspinlock)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Internal signal-related interfaces ***************************************/

/* Forward references */

struct task_group_s;
struct sigwork_s;

/* sig_initializee.c */

void               nxsig_initialize(void);

/* sig_action.c */

int                nxsig_dupactions(FAR struct task_group_s *group,
                                    FAR struct task_group_s *parent);
void               nxsig_release_action(FAR sigactq_t *sigact);

/* sig_default.c */

#ifdef CONFIG_SIG_DEFAULT
bool               nxsig_isdefault(FAR struct tcb_s *tcb, int signo);
bool               nxsig_iscatchable(int signo);
bool               nxsig_default_ignores(int signo);
_sa_handler_t      nxsig_default(FAR struct tcb_s *tcb, int signo,
                                 bool defaction);
int                nxsig_default_initialize(FAR struct tcb_s *tcb);
#else
#  define nxsig_default_ignores(signo) false
#endif
#if defined(CONFIG_SIG_SIGSTOP_ACTION) && defined(CONFIG_SCHED_HAVE_PARENT)
void               nxsig_notify_parent(pid_t pid, int code, int signo);
#endif

/* sig_dispatch.c */

int                nxsig_tcbdispatch(FAR struct tcb_s *stcb,
                                     FAR siginfo_t *info,
                                     bool group_dispatch,
                                     FAR const void *source, bool limit);
int                nxsig_dispatch(pid_t pid, FAR siginfo_t *info,
                                  bool thread, FAR const void *source,
                                  bool limit);
bool               nxsig_source_queued(pid_t pid, FAR const void *source,
                                       int signo);
#ifdef CONFIG_SIG_SIGSTOP_ACTION
void               nxsig_wake_waiters(FAR struct task_group_s *group,
                                      FAR siginfo_t *info);
#endif

/* sig_notification.c */

#ifdef HAVE_SIGEV_PTHREAD
int nxsig_prepare_thread(FAR const struct sigevent *event, bool oneshot,
                         FAR struct sigthread_s **result);
#endif

int                nxsig_notification_source(pid_t pid,
                                             FAR struct sigevent *event,
                                             int code,
                                             FAR struct sigwork_s *work,
                                             FAR const void *source);

/* sig_cleanup.c */

void               nxsig_discard_threadsignals(FAR struct tcb_s *stcb);
void               nxsig_release(FAR struct task_group_s *group);

/* sig_timedwait.c */

void nxsig_wait_irq(FAR struct tcb_s *wtcb, uint8_t signo,
                    uint8_t code, int errcode);

/* In files of the same name */

FAR sigq_t        *nxsig_alloc_pendingsigaction(void);
void               nxsig_deliver(FAR struct tcb_s *stcb);
void               nxsig_run_actions(FAR struct tcb_s *rtcb);
FAR sigactq_t     *nxsig_find_action_locked(FAR struct task_group_s *group,
                                            int signo);
FAR sigactq_t     *nxsig_find_action(FAR struct task_group_s *group,
                                     int signo);
void               nxsig_release_pendingsigaction(FAR sigq_t *sigq);
void               nxsig_release_pendingsignal(FAR sigpendq_t *sigpend);
FAR sigpendq_t    *nxsig_remove_pendingsignal(FAR struct tcb_s *stcb,
                                              int signo);
#ifndef CONFIG_DISABLE_ALL_SIGNALS
bool               nxsig_unmask_pendingsignal(void);
void               nxsig_restoremask(FAR struct tcb_s *rtcb,
                                     FAR const sigset_t *mask);

/****************************************************************************
 * Name: nxsig_setblocked
 *
 * Description:
 *   Set the signal mask of the thread tcb to set, without SIGKILL and
 *   SIGSTOP: no mask can block them.  Every change of the signal mask of a
 *   thread goes through this function, except the end of a thread
 *   (nxsig_blockall()).
 *
 * Input Parameters:
 *   tcb - The thread whose mask changes
 *   set - The new mask
 *
 ****************************************************************************/

static inline void nxsig_setblocked(FAR struct tcb_s *tcb,
                                    FAR const sigset_t *set)
{
  tcb->sigprocmask = *set;
  nxsig_delset(&tcb->sigprocmask, SIGKILL);
  nxsig_delset(&tcb->sigprocmask, SIGSTOP);
}

/****************************************************************************
 * Name: nxsig_blockall
 *
 * Description:
 *   Block all signals, SIGKILL and SIGSTOP too, for a thread that ends
 *   (pthread_exit(), the release of its TCB).  It runs no user code again,
 *   and a signal for its process must go to another thread: one that it
 *   took would end with it.
 *
 * Input Parameters:
 *   tcb - The thread that ends
 *
 ****************************************************************************/

static inline void nxsig_blockall(FAR struct tcb_s *tcb)
{
  sigfillset(&tcb->sigprocmask);
}

/****************************************************************************
 * Name: nxsig_clear_waitmask
 *
 * Description:
 *   Clear the set of signals that the thread tcb waits for.
 *
 * Input Parameters:
 *   tcb - The thread
 *
 ****************************************************************************/

static inline void nxsig_clear_waitmask(FAR struct tcb_s *tcb)
{
  sigemptyset(&tcb->sigwaitmask);
}
#else
static inline bool nxsig_unmask_pendingsignal(void)
{
  nxtask_kcancel();
  return false;
}
#endif

/* Inlined from sig_cleanup.c and sig_lowest.c: tiny helpers that are
 * called from several translation units, so keeping them out of line
 * pulls whole extra files into every build.
 */

#ifndef CONFIG_DISABLE_ALL_SIGNALS
static inline void nxsig_cleanup(FAR struct tcb_s *stcb)
{
#ifdef CONFIG_ENABLE_ALL_SIGNALS
  FAR sigq_t *sigq;

  /* Deallocate all entries in the list of pending signal actions */

  while ((sigq = (FAR sigq_t *)sq_remfirst(&stcb->sigpendactionq)) != NULL)
    {
      nxsig_release_pendingsigaction(sigq);
    }

  /* Deallocate all entries in the list of posted signal actions */

  while ((sigq = (FAR sigq_t *)sq_remfirst(&stcb->sigpostedq)) != NULL)
    {
      nxsig_release_pendingsigaction(sigq);
    }
#endif

  /* Misc. signal-related clean-up */

  nxsig_blockall(stcb);
  nxsig_clear_waitmask(stcb);
}
#endif

/* SIGKILL ends the process also when the thread that takes it is in a signal
 * handler, and before the handler of another signal starts.
 */

#ifdef CONFIG_SIG_SIGKILL_ACTION
#  define nxsig_iskill(signo) ((signo) == SIGKILL)

/* Is SIGKILL the next action of tcb, and does tcb not run a default action?
 * A default action is kernel code: it must run to its end.
 */

static inline bool nxsig_kill_queued(FAR struct tcb_s *tcb)
{
  FAR sigq_t *next = (FAR sigq_t *)sq_peek(&tcb->sigpendactionq);
  FAR sigq_t *curr = (FAR sigq_t *)sq_tail(&tcb->sigpostedq);

  return next != NULL && nxsig_iskill(next->info.si_signo) &&
         (curr == NULL || !curr->defaction);
}

/* Must SIGKILL interrupt the signal handler that tcb runs?  Not if the
 * process ends already: its end must not be interrupted.
 */

static inline bool nxsig_kill_handler(FAR struct tcb_s *tcb)
{
  return (tcb->flags & TCB_FLAG_SIGNAL_ACTION) != 0 &&
         (tcb->group->tg_flags & GROUP_FLAG_EXITING) == 0 &&
         nxsig_kill_queued(tcb);
}
#else
#  define nxsig_iskill(signo) false
#  define nxsig_kill_queued(tcb) false
#  define nxsig_kill_handler(tcb) false
#endif

static inline int nxsig_lowest(FAR sigset_t *set)
{
  int signo;

  for (signo = MIN_SIGNO; signo <= MAX_SIGNO; signo++)
    {
      if (nxsig_ismember(set, signo) == 1)
        {
          return signo;
        }
    }

  return ERROR;
}

#endif /* __SCHED_SIGNAL_SIGNAL_H */
