/****************************************************************************
 * sched/signal/sig_dispatch.c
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

#include <inttypes.h>
#include <limits.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/nuttx.h>
#include <nuttx/arch.h>
#include <nuttx/signal.h>
#include <nuttx/signalfd.h>
#include <nuttx/queue.h>

#include "sched/sched.h"
#include "group/group.h"
#include "semaphore/semaphore.h"
#include "signal/signal.h"
#include "mqueue/mqueue.h"
#include "timer/timer.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

#ifdef CONFIG_ENABLE_ALL_SIGNALS
struct sig_arg_s
{
  pid_t pid;
  bool need_restore;
  bool kill;         /* SIGKILL interrupts a signal handler */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_SMP
static int sig_handler(FAR void *cookie)
{
  FAR struct sig_arg_s *arg = cookie;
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
      return -ESRCH;
    }

  if (arg->need_restore)
    {
      atomic_and(&tcb->shared_flags, ~TCB_FLAG_CPU_LOCKED);
    }

  /* The signal handler can have returned meanwhile: then the task takes
   * SIGKILL from the queue itself, and must not be interrupted.
   */

  if (arg->kill ? nxsig_kill_handler(tcb) : tcb->sigdeliver != NULL)
    {
      up_schedule_sigaction(tcb);
    }

  leave_critical_section(flags);
  nxsched_put_tcb(tcb);

  return OK;
}
#endif

/****************************************************************************
 * Name: nxsig_add_prioritized_action
 *
 * Description:
 *   Insert a queued signal action in ascending signal number order,
 *   keeping FIFO order for equal signal numbers.  SIGKILL goes first: no
 *   handler of another signal runs before it.
 *
 ****************************************************************************/

static void nxsig_add_prioritized_action(FAR sigq_t *sigq,
                                         FAR sq_queue_t *queue)
{
  FAR sigq_t *prev = NULL;
  FAR sigq_t *curr;

  for (curr = (FAR sigq_t *)queue->head;
       curr != NULL && (nxsig_iskill(curr->info.si_signo) ||
                        (!nxsig_iskill(sigq->info.si_signo) &&
                         curr->info.si_signo <= sigq->info.si_signo));
       prev = curr, curr = curr->flink);

  if (prev != NULL)
    {
      sq_addafter((FAR sq_entry_t *)prev, (FAR sq_entry_t *)sigq, queue);
    }
  else
    {
      sq_addfirst((FAR sq_entry_t *)sigq, queue);
    }
}

/****************************************************************************
 * Name: nxsig_queue_action
 *
 * Description:
 *   Queue a signal action for delivery to a task.
 *
 * Returned Value:
 *   Returns 0 (OK) on success or a negated errno value on failure.
 *   *deliver is set to true if the caller must deliver the signal to the
 *   calling thread when it leaves the critical section.
 *
 * Assumptions:
 *   Called in critical section
 *
 ****************************************************************************/

static int nxsig_queue_action(FAR struct tcb_s *stcb,
                              FAR sigactq_t *sigact,
                              FAR siginfo_t *info,
                              FAR const void *source,
                              FAR bool *deliver)
{
  FAR sigq_t    *sigq;
  bool           kill;
  int            ret = OK;

  DEBUGASSERT(stcb != NULL && stcb->group != NULL);

  /* Check if a valid signal handler is available and if the signal is
   * unblocked. NOTE: There is no default action.
   */

  if ((sigact) && (sigact->act.sa_u._sa_sigaction))
    {
      /* Allocate a new element for the signal queue. NOTE:
       * nxsig_alloc_pendingsigaction will force a system crash if it is
       * unable to allocate memory for the signal data.
       */

      sigq = nxsig_alloc_pendingsigaction();
      if (!sigq)
        {
          ret = -ENOMEM;
        }
      else
        {
          /* Populate the new signal queue element */

          sigq->action._sa_sigaction = sigact->act.sa_u._sa_sigaction;
          sigq->flags = (uint8_t)sigact->act.sa_flags;
          sigq->mask = sigact->act.sa_mask;
          if ((sigact->act.sa_flags & SA_NODEFER) == 0)
            {
              sigaddset(&sigq->mask, info->si_signo);
            }

          memcpy(&sigq->info, info, sizeof(siginfo_t));
          sigq->info.si_user = sigact->act.sa_user;
          sigq->source = source;
#ifdef CONFIG_SIG_DEFAULT
          sigq->defaction = nxsig_isdefault(stcb, info->si_signo);
#endif

          /* Insert in ascending signal number order (FIFO within same) */

          kill = !nxsig_kill_handler(stcb);
          nxsig_add_prioritized_action(sigq, &(stcb->sigpendactionq));
          kill = kill && nxsig_kill_handler(stcb);

          /* Then schedule execution of the signal handling action on the
           * recipient's thread. SMP related handling will be done in
           * up_schedule_sigaction()
           *
           * A thread that is in a signal handler takes the next action when
           * the handler returns.  Only SIGKILL does not wait for that: it
           * interrupts the handler, once.  It never returns to the handler,
           * so the state that up_schedule_sigaction() saved for the return
           * from the handler can be lost.
           */

          if (!stcb->sigdeliver || kill)
            {
#ifdef CONFIG_SMP
              int cpu = stcb->cpu;
              int me  = this_cpu();

              stcb->sigdeliver = nxsig_deliver;
              if (cpu != me && stcb->task_state == TSTATE_TASK_RUNNING)
                {
                  struct sig_arg_s arg;

                  arg.pid  = stcb->pid;
                  arg.kill = kill;
                  if (atomic_or(&stcb->shared_flags, TCB_FLAG_CPU_LOCKED) &
                      TCB_FLAG_CPU_LOCKED)
                    {
                      arg.need_restore   = false;
                    }
                  else
                    {
                      arg.need_restore   = true;
                    }

                  nxsched_cpu_call_single(stcb->cpu, sig_handler, &arg);
                }
              else
#endif
                {
                  stcb->sigdeliver = nxsig_deliver;
                  if (stcb == this_task() && !up_interrupt_context())
                    {
                      /* Deliver the signal now, but out of the critical
                       * section: the handler must not run with it held.
                       */

                      *deliver = true;
                    }
                  else
                    {
                      up_schedule_sigaction(stcb);
                    }
                }
            }
        }
    }

  return ret;
}
#endif /* CONFIG_ENABLE_ALL_SIGNALS */

/****************************************************************************
 * Name: nxsig_alloc_pendingsignal
 *
 * Description:
 *   Allocate a pending signal list entry
 *
 * Assumptions:
 *   Called with g_sigpendingsignal locked
 *
 ****************************************************************************/

static FAR sigpendq_t *nxsig_alloc_pendingsignal(void)
{
  FAR sigpendq_t *sigpend;
  irqstate_t flags;

  /* Try to get the pending signal structure from the free list */

  flags = spin_lock_irqsave(&g_sigspinlock);
  sigpend = (FAR sigpendq_t *)sq_remfirst(&g_sigpendingsignal);
  if (!sigpend && up_interrupt_context())
    {
      /* If no pending signal structure is available in the free list,
       * then try the special list of structures reserved for
       * interrupt handlers
       */

      sigpend = (FAR sigpendq_t *)sq_remfirst(&g_sigpendingirqsignal);
    }

  spin_unlock_irqrestore(&g_sigspinlock, flags);
  return sigpend;
}

/****************************************************************************
 * Name: nxsig_find_pendingsignal
 *
 * Description:
 *   Find the pending signal of one target in the pending signal list: the
 *   signal sent to the thread 'tcb', or to the whole group if 'tcb' is
 *   NULL.  POSIX keeps the pending signals of each thread and of the
 *   process apart.
 *
 * Assumptions:
 *   Called with group->tg_sigpendingq locked
 *
 ****************************************************************************/

static FAR sigpendq_t *
nxsig_find_pendingsignal(FAR struct task_group_s *group, int signo,
                         FAR struct tcb_s *tcb)
{
  FAR sigpendq_t *sigpend = NULL;
  irqstate_t flags;

  DEBUGASSERT(group != NULL);

  /* Determining whether a signal is reliable or unreliable */

  if (SIGRTMIN <= signo && signo <= SIGRTMAX)
    {
      return sigpend;
    }

  /* Pending signals can be added from interrupt level. */

  flags = spin_lock_irqsave(&group->tg_lock);

  /* Search the list for a action pending on this signal */

  for (sigpend = (FAR sigpendq_t *)group->tg_sigpendingq.head;
       (sigpend && (sigpend->info.si_signo != signo ||
                    sigpend->tcb != tcb));
       sigpend = sigpend->flink)
    {
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);
  return sigpend;
}

/****************************************************************************
 * Name: nxsig_add_prioritized_signal
 *
 * Description:
 *   Insert a pending signal in ascending signal number order,
 *   keeping FIFO order for equal signal numbers.
 *
 ****************************************************************************/

static void nxsig_add_prioritized_signal(FAR sigpendq_t *sigpend,
                                         FAR sq_queue_t *queue)
{
  FAR sigpendq_t *prev = NULL;
  FAR sigpendq_t *curr;

  for (curr = (FAR sigpendq_t *)queue->head;
       curr != NULL && curr->info.si_signo <= sigpend->info.si_signo;
       prev = curr, curr = curr->flink);

  if (prev != NULL)
    {
      sq_addafter((FAR sq_entry_t *)prev, (FAR sq_entry_t *)sigpend, queue);
    }
  else
    {
      sq_addfirst((FAR sq_entry_t *)sigpend, queue);
    }
}

/****************************************************************************
 * Name: nxsig_add_pendingsignal
 *
 * Description:
 *   Add the specified signal to the signal pending list. NOTE: This
 *   function will queue only one entry for each pending signal. This
 *   was done intentionally so that a run-away sender cannot consume
 *   all of memory.
 *
 * Assumptions:
 *   Called with tg_sigpendingq locked
 *
 ****************************************************************************/

static FAR sigpendq_t *nxsig_add_pendingsignal(FAR struct tcb_s *stcb,
                                               FAR siginfo_t *info,
                                               bool group_dispatch,
                                               FAR const void *source)
{
  FAR struct task_group_s *group;
  FAR sigpendq_t *sigpend;
  irqstate_t flags;

  DEBUGASSERT(stcb != NULL && stcb->group != NULL);
  group = stcb->group;

  /* Check if the signal is already pending for the same target */

  sigpend = nxsig_find_pendingsignal(group, info->si_signo,
                                     group_dispatch ? NULL : stcb);
  if (sigpend != NULL)
    {
      /* The signal is already pending... retain only one copy */

      memcpy(&sigpend->info, info, sizeof(siginfo_t));
      sigpend->source = source;
    }

  /* No... There is nothing pending in the group for this signo */

  else
    {
      /* Allocate a new pending signal entry */

      sigpend = nxsig_alloc_pendingsignal();
      if (sigpend != NULL)
        {
          /* Put the signal information into the allocated structure */

          memcpy(&sigpend->info, info, sizeof(siginfo_t));
          sigpend->source = source;

          /* Mark the tcb which need to receive the signal. If any
           * thread in the group may receive it, set it to NULL
           */

          sigpend->tcb = group_dispatch ? NULL : stcb;

          /* Insert into the group pending signal list in priority order */

          flags = spin_lock_irqsave(&group->tg_lock);
          nxsig_add_prioritized_signal(sigpend, &group->tg_sigpendingq);
          spin_unlock_irqrestore(&group->tg_lock, flags);
        }
    }

  DEBUGASSERT(sigpend);

  return sigpend;
}

/****************************************************************************
 * Name: nxsig_alloc_dyn_pending
 *
 * Description:
 *   Dynamically allocate more pending signal and pending sigaction
 *   structures, if there are no more left.  On return with OK, the caller
 *   holds the critical section and both free lists have an entry, so the
 *   dispatch can take one of each.
 *
 *   This leaves the critical section for the allocation.  During that time
 *   another thread or CPU can take the entries that were free, also from
 *   the list that did not need an allocation.  So the lists are checked
 *   again each time the critical section is taken again, and the
 *   allocation is done again until both lists have an entry.  Extra
 *   entries stay in the lists and are freed after they get used.
 *
 * Assumptions:
 *   Called inside the critical section of nxsig_tcbdispatch(), which
 *   serializes all consumers of the free lists.  The lists themselves are
 *   modified under g_sigspinlock; the release paths only add to them, so
 *   an unlocked sq_empty() check can at worst cause one extra allocation.
 *
 ****************************************************************************/

static int nxsig_alloc_dyn_pending(FAR irqstate_t *flags)
{
  for (; ; )
    {
      FAR sigpendq_t *sigpend = NULL;
#ifdef CONFIG_ENABLE_ALL_SIGNALS
      FAR sigq_t *sigq = NULL;
      bool alloc_sigact = sq_empty(&g_sigpendingaction);
#endif
      bool alloc_signal = sq_empty(&g_sigpendingsignal);
      irqstate_t lockflags;
      int ret = OK;

#ifdef CONFIG_ENABLE_ALL_SIGNALS
      if (!alloc_signal && !alloc_sigact)
#else
      if (!alloc_signal)
#endif
        {
          return OK;
        }

      /* We can't do memory allocations in idle task or interrupt.  An
       * interrupt handler takes the structures reserved for it
       * (nxsig_alloc_pendingsignal(), nxsig_alloc_pendingsigaction()), if
       * any are left.
       */

      if (up_interrupt_context())
        {
          if (alloc_signal && sq_empty(&g_sigpendingirqsignal))
            {
              return -EAGAIN;
            }

#ifdef CONFIG_ENABLE_ALL_SIGNALS
          if (alloc_sigact && sq_empty(&g_sigpendingirqaction))
            {
              return -EAGAIN;
            }
#endif

          return OK;
        }

      if (sched_idletask())
        {
          return -EAGAIN;
        }

      /* Leave critical section for the duration of heap operations */

      leave_critical_section(*flags);

      /* Allocate more pending signals if there are no more */

      if (alloc_signal)
        {
          sigpend = kmm_malloc(sizeof(sigpendq_t));
        }

#ifdef CONFIG_ENABLE_ALL_SIGNALS
      /* Allocate more pending signal actions if there are no more */

      if (alloc_sigact)
        {
          sigq = kmm_malloc(sizeof(sigq_t));
        }
#endif

      /* Restore critical section and add the allocated structures to
       * the free pending queues
       */

      *flags = enter_critical_section();
      lockflags = spin_lock_irqsave(&g_sigspinlock);

      if (alloc_signal)
        {
          if (sigpend)
            {
              sigpend->type = SIG_ALLOC_DYN;
              sq_addfirst((sq_entry_t *)sigpend, &g_sigpendingsignal);
            }
          else
            {
              ret = -EAGAIN;
            }
        }

#ifdef CONFIG_ENABLE_ALL_SIGNALS
      if (alloc_sigact)
        {
          if (sigq)
            {
              sigq->type = SIG_ALLOC_DYN;
              sq_addfirst((sq_entry_t *)sigq, &g_sigpendingaction);
            }
          else
            {
              ret = -EAGAIN;
            }
        }
#endif

      spin_unlock_irqrestore(&g_sigspinlock, lockflags);

      if (ret < 0)
        {
          return ret;
        }

      /* Check both lists again: the entries may be gone meanwhile */
    }
}

/****************************************************************************
 * Name: nxsig_action_queued
 *
 * Description:
 *   Return true if a signal signo of source is queued for a handler of tcb.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

#ifdef CONFIG_ENABLE_ALL_SIGNALS
static bool nxsig_action_queued(FAR struct tcb_s *tcb,
                                FAR const void *source, int signo)
{
  FAR sq_entry_t *entry;

  for (entry = tcb->sigpendactionq.head; entry != NULL;
       entry = entry->flink)
    {
      FAR sigq_t *sigq = (FAR sigq_t *)entry;

      if (sigq->source == source && sigq->info.si_signo == signo)
        {
          return true;
        }
    }

  return false;
}
#endif

/****************************************************************************
 * Name: nxsig_queue_full
 *
 * Description:
 *   Return true if SIGQUEUE_MAX signals are pending, or queued for a signal
 *   handler, in the task group of stcb.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

static bool nxsig_queue_full(FAR struct tcb_s *stcb)
{
  FAR struct task_group_s *group = stcb->group;
  size_t count;
#if defined(CONFIG_ENABLE_ALL_SIGNALS) && defined(HAVE_GROUP_MEMBERS)
  FAR sq_entry_t *entry;
  FAR struct tcb_s *tcb;
#endif

  /* tg_lock also keeps the list of the threads */

  spin_lock(&group->tg_lock);
  count = sq_count(&group->tg_sigpendingq);

#ifdef CONFIG_ENABLE_ALL_SIGNALS
#  ifdef HAVE_GROUP_MEMBERS
  for (entry = group->tg_members.head; entry != NULL; entry = entry->flink)
    {
      tcb = container_of(entry, struct tcb_s, member);
      count += sq_count(&tcb->sigpendactionq);
    }
#  else
  count += sq_count(&stcb->sigpendactionq);
#  endif
#endif

  spin_unlock(&group->tg_lock);
  return count >= SIGQUEUE_MAX;
}

/****************************************************************************
 * Name: nxsig_wake_waiter
 *
 * Description:
 *   Wake up the thread pid if it waits for the signal of arg (a siginfo),
 *   and give it the signal information.  A function of
 *   nxsig_wake_waiters().
 *
 * Assumptions:
 *   Called in a critical section with the scheduler locked.
 *
 ****************************************************************************/

#ifdef CONFIG_SIG_SIGSTOP_ACTION
static int nxsig_wake_waiter(pid_t pid, FAR void *arg)
{
  FAR siginfo_t *info = arg;
  FAR struct tcb_s *rtcb = this_task();
  FAR struct tcb_s *tcb = nxsched_get_tcb(pid);

  if (tcb != NULL && tcb->task_state == TSTATE_WAIT_SIG &&
      nxsig_ismember(&tcb->sigwaitmask, info->si_signo) == 1)
    {
      if (tcb->sigunbinfo != NULL)
        {
          memcpy(tcb->sigunbinfo, info, sizeof(siginfo_t));
        }

      sigemptyset(&tcb->sigwaitmask);
      tcb_timer_cancel(tcb);

      /* Remove the task from waiting list */

      dq_rem((FAR dq_entry_t *)tcb, list_waitingforsignal());

      /* Add the task to ready-to-run task list and
       * perform the context switch if one is needed
       */

      if (nxsched_add_readytorun(tcb))
        {
          up_switch_context(this_task(), rtcb);
        }
    }

  nxsched_put_tcb(tcb);
  return 0;
}
#endif

/****************************************************************************
 * Name: nxsig_default_ignored
 *
 * Description:
 *   Return true if the signal is at a default action that ignores it
 *   (SIGURG, and SIGCONT, whose continue happens in nxsig_tcbdispatch()).
 *   Its default action has an entry, but the entry does nothing.
 *
 *   SIGCONT is not ignored while a stop of stcb is queued or runs:
 *   nxsched_suspend() then looks for the queued SIGCONT, and does not stop
 *   the thread.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

#ifdef CONFIG_SIG_DEFAULT
static bool nxsig_default_ignored(FAR struct tcb_s *stcb, int signo)
{
#ifdef CONFIG_SIG_SIGSTOP_ACTION
  FAR sq_queue_t *queue[2];
  FAR sq_entry_t *entry;
  int i;
#endif

  if (!nxsig_isdefault(stcb, signo) || !nxsig_default_ignores(signo))
    {
      return false;
    }

#ifdef CONFIG_SIG_SIGSTOP_ACTION
  if (signo == SIGCONT)
    {
      queue[0] = &stcb->sigpendactionq;
      queue[1] = &stcb->sigpostedq;
      for (i = 0; i < 2; i++)
        {
          sq_for_every(queue[i], entry)
            {
              switch (((FAR sigq_t *)entry)->info.si_signo)
                {
                  case SIGSTOP:
                  case SIGTSTP:
                  case SIGTTIN:
                  case SIGTTOU:
                    return false;

                  default:
                    break;
                }
            }
        }
    }
#endif

  return true;
}
#else
#  define nxsig_default_ignored(stcb, signo) false
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_wakeup_task
 *
 * Description:
 *   Wake up a task that is waiting for a signal:
 *
 *   - Copy the signal information to the task's signal unblock info if
 *     available.
 *   - Clear the task's signal wait mask.
 *   - Cancel the wait timer if it is active.
 *   - Remove the task from the waiting-for-signal list.
 *   - Add the task to the ready-to-run list and perform context switch
 *     if necessary.
 *
 *   This function should be called when a signal is delivered to a task
 *   that is currently blocked waiting for signals, to resume its
 *   execution.
 *
 * Input Parameters:
 *   stcb - Pointer to the task control block of the task to be woken up.
 *   info - Pointer to the signal information that caused the wakeup.
 *   source - The POSIX timer of the signal, or NULL.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void nxsig_wakeup_task(FAR struct tcb_s *stcb,
                              FAR siginfo_t *info,
                              FAR const void *source)
{
  FAR struct tcb_s *rtcb = this_task();

  if (stcb->sigunbinfo != NULL)
    {
      memcpy(stcb->sigunbinfo, info, sizeof(siginfo_t));

      /* A timer signal that a sigwaitinfo() accepts now: the overrun
       * count of the timer now.  A pending signal that is sent again can
       * be older than this dispatch.
       */

      if (source != NULL)
        {
          stcb->sigunbinfo->si_overrun =
            timer_signal_overrun(source, info->si_signo);
        }
    }

  sigemptyset(&stcb->sigwaitmask);
  tcb_timer_cancel(stcb);

  /* Remove the task from waiting list */

  dq_rem((FAR dq_entry_t *)stcb, list_waitingforsignal());

  /* Add the task to ready-to-run task list and perform the context
   * switch if one is needed.
   */

  if (nxsched_add_readytorun(stcb))
    {
      up_switch_context(this_task(), rtcb);
    }
}

/****************************************************************************
 * Name: nxsig_tcbdispatch
 *
 * Description:
 *   All signals received the task (whatever the source) go through this
 *   function to be processed. This function is responsible for:
 *
 *   - Determining if the signal is blocked.
 *   - Queuing and dispatching signal actions
 *   - Unblocking tasks that are waiting for signals
 *   - Queuing pending signals.
 *
 *   This function will deliver the signal to the task associated with
 *   the specified TCB. This function should *not* typically be used
 *   to dispatch signals since it will *not* follow the group signal
 *   deliver algorithms.
 *
 *   source is the POSIX timer that sends the signal, or NULL.  It goes into
 *   the pending or queued entry, so that the timer can see that its signal
 *   is still queued (nxsig_source_queued()).
 *
 *   limit is true for sigqueue() and pthread_sigqueue(): the signal is not
 *   sent if SIGQUEUE_MAX signals are queued in the task group of stcb.
 *
 * Returned Value:
 *   Returns 0 (OK) on success or a negated errno value on failure.
 *
 ****************************************************************************/

int nxsig_tcbdispatch(FAR struct tcb_s *stcb, FAR siginfo_t *info,
                      bool group_dispatch, FAR const void *source,
                      bool limit)
{
  irqstate_t flags;
  int masked;
  int ret = OK;
  FAR sigpendq_t *sigpend = NULL;
#ifdef CONFIG_ENABLE_ALL_SIGNALS
  FAR sigactq_t *sigact;
  bool deliver = false;
#endif
#if defined(CONFIG_SIG_SIGSTOP_ACTION) && defined(CONFIG_SCHED_HAVE_PARENT)
  pid_t contpid = INVALID_PROCESS_ID;
#endif
  bool ignored = false;

  DEBUGASSERT(stcb != NULL && info != NULL);

  sinfo("TCB=%p pid=%d signo=%d code=%d value=%d masked=%s\n",
        stcb, stcb->pid, info->si_signo, info->si_code,
        info->si_value.sival_int,
        sigismember(&stcb->sigprocmask, info->si_signo) == 1 ? "YES" : "NO");

  /* Return ESRCH when thread was in exit processing */

  if ((atomic_read(&stcb->shared_flags) & TCB_FLAG_EXIT_PROCESSING) != 0)
    {
      ret = -ESRCH;
    }

  /* Don't actually send a signal for signo 0. */

  else if (info->si_signo != 0)
    {
      /* Masked signal actions */

      flags = enter_critical_section();

      /* Make sure that there is always at least one sigpednq and sigq
       * structure available, in case one needs to be queued later. Note
       * that this breaks the critical section if it needs to allocate any
       * new structures. So it needs to be done here before using the task
       * state or sigprocmask.
       */

      ret = nxsig_alloc_dyn_pending(&flags);
      if (ret < 0)
        {
          leave_critical_section(flags);
          return ret;
        }

      /* Check the exit again, in the critical section that queues the
       * signal: the exit sets the flag in a critical section and then
       * discards the signals pending for the thread.
       */

      if ((atomic_read(&stcb->shared_flags) &
           TCB_FLAG_EXIT_PROCESSING) != 0)
        {
          leave_critical_section(flags);
          return -ESRCH;
        }

      /* Count the queued signals in the critical section that queues this
       * one, so that other senders cannot pass the limit meanwhile.
       */

      if (limit && nxsig_queue_full(stcb))
        {
          leave_critical_section(flags);
          return -EAGAIN;
        }

      masked = nxsig_ismember(&stcb->sigprocmask, info->si_signo);

#ifdef CONFIG_ENABLE_ALL_SIGNALS
      /* An unmasked signal without an action is ignored.  It is discarded:
       * it is not added to the pending signals, and it does not interrupt
       * a wait.  Kernel threads keep the old behaviour: the OS wakes them
       * with signals that have no action.
       *
       * So is an unmasked signal at a default action that ignores it
       * (POSIX, nxsig_default_ignored()).
       */

      if (masked == 0 &&
          (stcb->flags & TCB_FLAG_TTYPE_MASK) != TCB_FLAG_TTYPE_KERNEL)
        {
          ignored = nxsig_find_action(stcb->group, info->si_signo) == NULL ||
                    nxsig_default_ignored(stcb, info->si_signo);
        }
#endif

#ifdef CONFIG_LIB_SYSCALL
      /* Check if the signal is masked OR if the signal is received while
       * we are processing a system call -- in either case, it will be
       * added to the list of pending signals. Unmasked user signal
       * actions will be deferred while we process the system call.
       *
       * If a thread calls a blocking system call, the thread will still
       * be unblocked when the signal occurs (see OTHER SIGNAL HANDLING
       * below), but any associated user signal action will be deferred
       * until the system call returns. For example, if the application
       * calls sem_wait(), the following would occur:
       *
       *   1. System call entry logic will block user signal handling and
       *      call sem_wait() in kernel mode.
       *   2. sem_wait() will block,
       *   3. The receipt of the signal will cause any signal action to
       *      pend but will unblock sem_wait(),
       *   4. The sem_wait() system call will awaken and return EINTR,
       *   5. The pending signal action will occur after the sem_wait()
       *      system call returns to user mode.
       *
       * Syscall handlers (and logic-in-general within the OS) should not
       * use signal handlers.
       */

      if ((masked == 1) || (stcb->flags & TCB_FLAG_SYSCALL) != 0)
#else
      /* Check if the signal is masked. In that case, it will be added to
       * the list of pending signals.
       */

      if (masked == 1)
#endif
        {
          /* Check if the task is waiting for this pending signal. If so,
           * then unblock it. This must be performed in a critical section
           * because signals can be queued from the interrupt level.
           */

          if (stcb->task_state == TSTATE_WAIT_SIG &&
              ((masked == 0 && !ignored) ||
               (nxsig_ismember(&stcb->sigwaitmask, info->si_signo) == 1)))
            {
              nxsig_wakeup_task(stcb, info, source);

#if defined(CONFIG_LIB_SYSCALL) && defined(CONFIG_ENABLE_ALL_SIGNALS)
              /* Must also add signal action if in system call */

              if (masked == 0 && !ignored)
                {
                  sigpend = nxsig_add_pendingsignal(stcb, info,
                                                    group_dispatch, source);

                  /* The pending entry may be released as soon as the
                   * critical section is left (see
                   * nxsig_unmaskpendingsignal()), so the signalfd poll
                   * waiters must be notified while it is still owned.
                   * The waiters are anchored on the task group, so this
                   * never touches an fd-scoped device a concurrent close
                   * may free.
                   */

                  if (sigpend != NULL)
                    {
                      signalfd_notify(stcb->group,
                                      sigpend->info.si_signo);
                    }
                }
#endif
            }

          /* Its not one we are waiting for... Add it to the list of
           * pending signals, unless it is ignored.
           */

          else if (!ignored)
            {
              sigpend = nxsig_add_pendingsignal(stcb, info,
                                                group_dispatch, source);

              /* The pending entry may be released as soon as the critical
               * section is left (see nxsig_unmaskpendingsignal()), so the
               * signalfd poll waiters must be notified while it is still
               * owned.  The waiters are anchored on the task group, so
               * this never touches an fd-scoped device a concurrent close
               * may free.
               */

              if (sigpend != NULL)
                {
                  signalfd_notify(stcb->group, sigpend->info.si_signo);
                }
            }
        }

      /* Unmasked signal actions */

      else
        {
#ifdef CONFIG_ENABLE_ALL_SIGNALS
          /* Find if there is a group sigaction associated with this
           * signal.  An ignored signal queues nothing.
           */

          sigact = ignored ? NULL :
                   nxsig_find_action(stcb->group, info->si_signo);

          /* Queue any sigaction's requested by this task. */

          ret = nxsig_queue_action(stcb, sigact, info, source, &deliver);
#endif

          /* Check if the task is waiting for an unmasked signal. If so,
           * then unblock it. This must be performed in a critical section
           * because signals can be queued from the interrupt level.  An
           * ignored signal does not end nanosleep(), pause() or
           * sigsuspend(): it wakes only sigwaitinfo() and sigtimedwait()
           * when they wait for it.
           */

          if (stcb->task_state == TSTATE_WAIT_SIG &&
              (!ignored ||
               nxsig_ismember(&stcb->sigwaitmask, info->si_signo) == 1))
            {
              nxsig_wakeup_task(stcb, info, source);
            }

          /* If the task neither was waiting for the signal nor had a
           * signal handler attached to the signal, then the default action
           * is simply to ignore the signal
           */
        }

      /* Other signal handling */

      /* Performed only if the signal is unmasked. These actions also must
       * happen within a system call.
       */

      if (masked == 0)
        {
          /* If the task is blocked waiting for a semaphore, then that task
           * must be unblocked when a signal is received.
           */

          if (stcb->task_state == TSTATE_WAIT_SEM && !ignored)
            {
              /* Not for an uninterruptible semaphore in a system call:
               * the handler runs only when the call returns, and the wait
               * would block again.
               */

              if ((stcb->flags & TCB_FLAG_SYSCALL) == 0 ||
                  (stcb->flags & TCB_FLAG_UNINTERRUPTIBLE) == 0)
                {
                  nxsem_wait_irq(stcb, EINTR);
                }
            }

#if !defined(CONFIG_DISABLE_MQUEUE) || !defined(CONFIG_DISABLE_MQUEUE_SYSV)
          /* If the task is blocked waiting on a message queue, then that
           * task must be unblocked when a signal is received.
           */

          else if ((stcb->task_state == TSTATE_WAIT_MQNOTEMPTY ||
                    stcb->task_state == TSTATE_WAIT_MQNOTFULL) &&
                   !ignored)
            {
              nxmq_wait_irq(stcb, EINTR);
            }
#endif

#ifdef CONFIG_SIG_SIGSTOP_ACTION
          /* If the task was stopped by SIGSTOP or SIGTSTP, then unblock
           * the task if SIGCONT is received.  SIGKILL also unblocks it,
           * so that it can end.
           */

          else if (stcb->task_state == TSTATE_TASK_STOPPED &&
                   (info->si_signo == SIGCONT || info->si_signo == SIGKILL))
            {
#ifdef HAVE_GROUP_MEMBERS
              group_continue(stcb);
#else
              FAR struct tcb_s *rtcb = this_task();

              /* Remove the task from waiting list */

              dq_rem((FAR dq_entry_t *)stcb, list_stoppedtasks());

              /* Add the task to ready-to-run task list and
               * perform the context switch if one is needed
               */

              if (nxsched_add_readytorun(stcb))
                {
                  up_switch_context(this_task(), rtcb);
                }
#endif
            }
#endif

#if defined(CONFIG_SIG_SIGSTOP_ACTION) && defined(CONFIG_SCHED_HAVE_PARENT)
          /* SIGCONT continues a stopped process: tell the parent when the
           * critical section is free (its SIGCHLD handler can run).
           */

          if (info->si_signo == SIGCONT &&
              (stcb->group->tg_flags & GROUP_FLAG_STOPPED) != 0)
            {
              stcb->group->tg_flags &= ~GROUP_FLAG_STOPPED;
              contpid = stcb->group->tg_pid;
            }
#endif
        }

      leave_critical_section(flags);

#ifdef CONFIG_ENABLE_ALL_SIGNALS
      /* Run the signal handlers of the calling thread, now that the
       * critical section is free.
       */

      if (deliver)
        {
          nxsig_run_actions(stcb);
        }
#endif

#if defined(CONFIG_SIG_SIGSTOP_ACTION) && defined(CONFIG_SCHED_HAVE_PARENT)
      if (contpid != INVALID_PROCESS_ID)
        {
          nxsig_notify_parent(contpid, CLD_CONTINUED, SIGCONT);
        }
#endif

      /* In case nxsig_ismember failed due to an invalid signal number */

      if (masked < 0)
        {
          ret = -EINVAL;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: nxsig_dispatch
 *
 * Description:
 *   This is the front-end for nxsig_tcbdispatch that should be typically
 *   be used to dispatch a signal. If HAVE_GROUP_MEMBERS is defined,
 *   then function will follow the group signal delivery algorithms:
 *
 *   This front-end does the following things before calling
 *   nxsig_tcbdispatch.
 *
 *     With HAVE_GROUP_MEMBERS defined:
 *     - Get the TCB associated with the pid.
 *     - If the TCB was found, get the group from the TCB.
 *     - If the PID has already exited, lookup the group that that was
 *       started by this task.
 *     - Use the group to pick the TCB to receive the signal
 *     - Call nxsig_tcbdispatch with the TCB
 *
 *     With HAVE_GROUP_MEMBERS *not* defined
 *     - Get the TCB associated with the pid.
 *     - Call nxsig_tcbdispatch with the TCB
 *
 *   source is the POSIX timer that sends the signal, or NULL.  limit is
 *   true for sigqueue() and pthread_sigqueue() (see nxsig_tcbdispatch()).
 *
 * Returned Value:
 *   Returns 0 (OK) on success or a negated errno value on failure.
 *
 ****************************************************************************/

int nxsig_dispatch(pid_t pid, FAR siginfo_t *info, bool thread,
                   FAR const void *source, bool limit)
{
  int ret = -ESRCH;

#ifdef HAVE_GROUP_MEMBERS
  if (!thread)
    {
      /* Find the group by process PID and call group signal() to send the
       * signal to the correct group member.
       */

      FAR struct task_group_s *group = task_getgroup(pid);

      /* Did we locate the group, and is it not on its way out? */

      if (group != NULL &&
          (group->tg_flags & GROUP_FLAG_EXITING) == 0)
        {
          ret = group_signal(group, info, source, limit);
        }
    }
  else
#endif
    {
      /* Get the TCB associated with the thread TID */

      FAR struct tcb_s *stcb = nxsched_get_tcb(pid);

      if (stcb != NULL)
        {
          ret = nxsig_tcbdispatch(stcb, info, false, source, limit);
          nxsched_put_tcb(stcb);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: nxsig_source_queued
 *
 * Description:
 *   Return true if a signal signo of source (a POSIX timer) is still
 *   pending or queued for a signal handler in the task group of pid.  A
 *   signal that a handler runs for, or that sigwaitinfo() accepted, is not
 *   queued any more.  signo tells the timer from a deleted timer that had
 *   the same address.
 *
 * Assumptions:
 *   May be called from an interrupt handler.
 *
 ****************************************************************************/

bool nxsig_source_queued(pid_t pid, FAR const void *source, int signo)
{
  FAR struct task_group_s *group;
  FAR struct tcb_s *tcb;
  FAR sq_entry_t *entry;
  irqstate_t flags;
  bool found = false;

  flags = enter_critical_section();
  tcb = nxsched_get_tcb(pid);
  group = tcb != NULL ? tcb->group : NULL;
  if (group == NULL)
    {
      leave_critical_section(flags);
      nxsched_put_tcb(tcb);
      return false;
    }

  /* The pending signals of the group, then the signals queued for a
   * handler of each thread.  tg_lock also keeps the list of the threads.
   */

  spin_lock(&group->tg_lock);
  for (entry = group->tg_sigpendingq.head; entry != NULL && !found;
       entry = entry->flink)
    {
      FAR sigpendq_t *sigpend = (FAR sigpendq_t *)entry;

      found = sigpend->source == source && sigpend->info.si_signo == signo;
    }

#ifdef CONFIG_ENABLE_ALL_SIGNALS
#  ifdef HAVE_GROUP_MEMBERS
  for (entry = group->tg_members.head; entry != NULL && !found;
       entry = entry->flink)
    {
      found = nxsig_action_queued(container_of(entry, struct tcb_s, member),
                                  source, signo);
    }
#  else
  found = found || nxsig_action_queued(tcb, source, signo);
#  endif
#endif

  spin_unlock(&group->tg_lock);
  leave_critical_section(flags);
  nxsched_put_tcb(tcb);
  return found;
}

/****************************************************************************
 * Name: nxsig_wake_waiters
 *
 * Description:
 *   Wake up each thread of a task group that waits for the signal of info
 *   (sigwaitinfo(), sigtimedwait(), waitpid(), waitid()), and give it info.
 *   The signal is not sent: it does not become pending, and no handler
 *   runs.  The parent of a child that stopped or continued uses it when
 *   the SIGCHLD action of the parent has SA_NOCLDSTOP: waitpid() must
 *   still see the event.
 *
 * Input Parameters:
 *   group - The task group
 *   info  - The signal information
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   Called from a critical section.
 *
 ****************************************************************************/

#ifdef CONFIG_SIG_SIGSTOP_ACTION
void nxsig_wake_waiters(FAR struct task_group_s *group, FAR siginfo_t *info)
{
  sched_lock();
#ifdef HAVE_GROUP_MEMBERS
  group_foreachchild(group, nxsig_wake_waiter, info);
#else
  nxsig_wake_waiter(group->tg_pid, info);
#endif
  sched_unlock();
}
#endif
