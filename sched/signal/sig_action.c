/****************************************************************************
 * sched/signal/sig_action.c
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
#include <signal.h>
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/queue.h>
#include <nuttx/signal.h>
#include <nuttx/spinlock.h>

#ifdef CONFIG_FDPIC
#  include <nuttx/fdpic.h>
#endif

#include "sched/sched.h"
#include "group/group.h"
#include "signal/signal.h"

/****************************************************************************
 * Preprocessor definitions
 ****************************************************************************/

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* judges if a sigaction instance is a preallocated one */

#if CONFIG_SIG_PREALLOC_ACTIONS > 0
static inline_function bool is_prealloc_action(FAR sigactq_t *sigact)
{
  uintptr_t prealloc_base = (uintptr_t)&g_sigactions;
  uintptr_t ptr           = (uintptr_t)(sigact);

  return ptr >= prealloc_base &&
         ptr < prealloc_base + sizeof(sigaction_prealloc_t);
}
#else
#  define is_prealloc_action(sigact) false
#endif

/****************************************************************************
 * Name: nxsig_alloc_actionblock
 *
 * Description:
 *   Allocate a block of signal actions and place them
 *   on the free list.
 *
 ****************************************************************************/

static int nxsig_alloc_actionblock(void)
{
  FAR sigactq_t *sigact;
  irqstate_t flags;
  int i;

  /* Allocate a block of signal actions */

  sigact = kmm_malloc((sizeof(sigactq_t)) * CONFIG_SIG_ALLOC_ACTIONS);
  if (sigact == NULL)
    {
      return -ENOMEM;
    }

  flags = spin_lock_irqsave(&g_sigspinlock);

  for (i = 0; i < CONFIG_SIG_ALLOC_ACTIONS; i++)
    {
      sq_addlast((FAR sq_entry_t *)sigact++, &g_sigfreeaction);
    }

  spin_unlock_irqrestore(&g_sigspinlock, flags);
  return OK;
}

/****************************************************************************
 * Name: nxsig_alloc_action
 *
 * Description:
 *   Allocate a new element for a sigaction queue
 *
 ****************************************************************************/

static FAR sigactq_t *nxsig_alloc_action(void)
{
  FAR sigactq_t *sigact;
  irqstate_t flags;

  /* Try to get the signal action structure from the free list */

  flags = spin_lock_irqsave(&g_sigspinlock);
  sigact = (FAR sigactq_t *)sq_remfirst(&g_sigfreeaction);
  spin_unlock_irqrestore(&g_sigspinlock, flags);

  /* Check if we got one via loop as not in critical section now */

  while (!sigact)
    {
      /* Add another block of signal actions to the list */

      if (nxsig_alloc_actionblock() < 0)
        {
          break;
        }

      /* And try again */

      flags = spin_lock_irqsave(&g_sigspinlock);
      sigact = (FAR sigactq_t *)sq_remfirst(&g_sigfreeaction);
      spin_unlock_irqrestore(&g_sigspinlock, flags);
    }

  return sigact;
}

/****************************************************************************
 * Name: nxsig_discard_pending
 *
 * Description:
 *   Discard the pending signals signo of the task group, also when they
 *   are blocked.
 *
 ****************************************************************************/

static void nxsig_discard_pending(FAR struct task_group_s *group, int signo)
{
  FAR sigpendq_t *sigpend;
  sq_queue_t sigpendq;
  irqstate_t flags;

  sq_init(&sigpendq);

  flags = spin_lock_irqsave(&group->tg_lock);

  /* Traverse the pending signal queue
   * to find signals with matching signo
   */

  sigpend = (FAR sigpendq_t *)group->tg_sigpendingq.head;
  while (sigpend)
    {
      FAR sigpendq_t *next_sigpend = sigpend->flink;

      if (sigpend->info.si_signo == signo)
        {
          /* Remove the pending signal from the group's pending queue */

          sq_rem((FAR sq_entry_t *)sigpend, &group->tg_sigpendingq);

          /* Add it to the temporary queue for later release
           * We cannot call nxsig_release_pendingsignal() here: it may
           * call kmm_free(), which must not happen while holding the
           * group spinlock.
           */

          sq_addlast((FAR sq_entry_t *)sigpend, &sigpendq);
        }

      sigpend = next_sigpend;
    }

  spin_unlock_irqrestore(&group->tg_lock, flags);

  /* Now release the collected pending signals outside the spinlock */

  sigpend = (FAR sigpendq_t *)sigpendq.head;
  while (sigpend)
    {
      FAR sigpendq_t *next_sigpend = sigpend->flink;

      nxsig_release_pendingsignal(sigpend);
      sigpend = next_sigpend;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsig_action and sigaction
 *
 * Description:
 *   This function allows the calling process to examine and/or specify the
 *   action to be associated with a specific signal.
 *
 *   The structure sigaction, used to describe an action to be taken, is
 *   defined to include the following members:
 *
 *   - sa_u.sa_handler:  Pointer to a signal-catching function
 *   - sa_u.sa_sigaction:  Alternative form of the signal-catching function
 *   - sa_mask: An additional set of signals to be blocked during execution
 *       of a signal catching function
 *   - sa_flags.  Special flags to affect the behavior of a signal.
 *
 *   If the argument 'act' is not NULL, it points to a structure specifying
 *   the action to be associated with the specified signal.  If the argument
 *   'oact' is not NULL, the action previously associated with the signal
 *   is stored in the location pointed to by the argument 'oact.'
 *
 *   When a signal is caught by a signal-catching function installed by
 *   sigaction() function, a new signal mask is calculated and installed for
 *   the duration of the signal-catching function.  This mask is formed by
 *   taking the union of the current signal mask and the value of the
 *   sa_mask for the signal being delivered and then including the signal
 *   being delivered.  If and when the user's signal handler returns, the
 *   original signal mask is restored.
 *
 *   Once an action is installed for a specific signal, it remains installed
 *   until another action is explicitly requested by another call to
 *   sigaction().
 *
 *   nxsig_action() is an internal version of sigaction that adds an
 *   additional parameter, force, that is used to set default signal actions
 *   (which may not normally be settable).  nxsig_action() does not alter the
 *   errno variable.
 *
 * Input Parameters:
 *   sig   - Signal of interest
 *   act   - Location of new handler
 *   oact  - Location to store only handler
 *   force - Force setup of the signal handler, even if it cannot normally
 *           be caught or ignored (nxsig_action only)
 *
 * Returned Value:
 *   nxsig_action:
 *     Zero (OK) is returned on success; a negated errno value is returned
 *     on failure
 *   sigaction:
 *     Zero (OK) is returned on success; -1 (ERROR) is returned on any
 *     failure if the signal number is invalid with the errno set
 *     appropriately
 *
 * Assumptions:
 *
 * POSIX Compatibility:
 * - If CONFIG_SIG_DEFAULT is not defined, then there are no default actions
 *   so the special value SIG_DFL is treated like SIG_IGN.
 * - All sa_flags in struct sigaction of act input are ignored (all
 *   treated like SA_SIGINFO). The one exception is if
 *   CONFIG_SCHED_CHILD_STATUS is defined; then SA_NOCLDWAIT is supported but
 *   only for SIGCHLD.  SIGCHLD set to SIG_IGN has the same effect if
 *   CONFIG_SIG_DEFAULT is defined.
 *
 ****************************************************************************/

int nxsig_action(int signo, FAR const struct sigaction *act,
                 FAR struct sigaction *oact, bool force)
{
  FAR struct tcb_s *rtcb = this_task();
  FAR struct task_group_s *group;
  FAR sigactq_t *sigact;
  _sa_handler_t handler;
  irqstate_t flags;

  /* Since sigactions can only be installed from the running thread of
   * execution, no special precautions should be necessary.
   */

  DEBUGASSERT(rtcb != NULL);

  group = rtcb->group;

  /* If the value of group is null, the task may have exited */

  if (group == NULL)
    {
      return -EINVAL;
    }

  /* Verify the signal number */

  if (!GOOD_SIGNO(signo))
    {
      return -EINVAL;
    }

#ifdef CONFIG_SIG_DEFAULT
  /* Check if the user is trying to catch or ignore a signal that cannot be
   * caught or ignored.
   */

  if (act != NULL && !force && act->sa_handler != SIG_DFL &&
      !nxsig_iscatchable(signo))
    {
      return -EINVAL;
    }
#endif

  /* Return the old sigaction value if so requested */

  if (oact != NULL)
    {
      flags = spin_lock_irqsave(&group->tg_lock);
      sigact = nxsig_find_action_locked(group, signo);

#ifdef CONFIG_SIG_DEFAULT
      if (sigact != NULL && nxsig_isdefault(rtcb, signo))
        {
          /* Return SIG_DFL if the default signal is attached */

          oact->sa_handler = SIG_DFL;
          oact->sa_flags   = SA_SIGINFO;
          sigemptyset(&oact->sa_mask);
        }
      else
#endif
      if (sigact != NULL)
        {
          /* Return the old signal action */

          oact->sa_handler = sigact->act.sa_handler;
          oact->sa_mask    = sigact->act.sa_mask;
          oact->sa_flags   = sigact->act.sa_flags;
          oact->sa_user    = sigact->act.sa_user;
        }
      else
        {
          /* No action attached: the signal is ignored, or it is at a
           * default action that ignores it.
           */

#ifdef CONFIG_SIG_DEFAULT
          oact->sa_handler = nxsig_isdefault(rtcb, signo) ?
                             SIG_DFL : SIG_IGN;
#else
          oact->sa_handler = NULL;
#endif
          oact->sa_flags   = 0;
          sigemptyset(&oact->sa_mask);
        }

#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(CONFIG_SCHED_CHILD_STATUS)
      /* Report SA_NOCLDWAIT, so that a restore of oact keeps it */

      if (signo == SIGCHLD &&
          (atomic_read(&group->tg_flags) & GROUP_FLAG_NOCLDWAIT) != 0)
        {
          oact->sa_flags |= SA_NOCLDWAIT;
        }
#endif

      spin_unlock_irqrestore(&group->tg_lock, flags);
    }

  /* If the argument act is a null pointer, signal handling is unchanged;
   * thus, the call can be used to inquire about the current handling of
   * a given signal.
   */

  if (act == NULL)
    {
      return OK;
    }

  handler = act->sa_handler;

#ifdef CONFIG_FDPIC
  /* Resolve the handler here, the innermost common code, so it happens
   * exactly once.  SIG_ERR, SIG_IGN, SIG_DFL and SIG_HOLD are small
   * integers rather than addresses, so exclude them by hand.
   */

  if (handler != SIG_ERR && handler != SIG_IGN && handler != SIG_DFL &&
      handler != SIG_HOLD)
    {
      handler = (_sa_handler_t)fdpic_callback((FAR void *)handler);
    }
#endif

#ifdef CONFIG_SIG_DEFAULT
  /* If the caller is setting the handler to SIG_DFL, then we need to
   * replace this with the correct, internal default signal action handler.
   */

  if (handler == SIG_DFL)
    {
      /* nxsig_default() may returned SIG_IGN */

      handler = nxsig_default(rtcb, signo, true);
    }
  else
    {
      /* We will be replacing the default action (or ignoring it) */

      nxsig_default(rtcb, signo, false);
    }
#endif

  /* Handle the case where no sigaction is supplied (SIG_IGN) */

  if (handler == SIG_IGN)
    {
      /* Remove any existing sigaction container under tg_lock to avoid
       * double-freeing if two threads concurrently ignore the same signal.
       */

      flags = spin_lock_irqsave(&group->tg_lock);
      sigact = nxsig_find_action_locked(group, signo);
      if (sigact != NULL)
        {
          sq_rem((FAR sq_entry_t *)sigact, &group->tg_sigactionq);
        }

      spin_unlock_irqrestore(&group->tg_lock, flags);

      if (sigact != NULL)
        {
          nxsig_release_action(sigact);
        }
    }

  /* A sigaction has been supplied */

  else
    {
      FAR sigactq_t *newact = NULL;
      sigset_t mask = act->sa_mask;

      /* No handler blocks SIGKILL or SIGSTOP: they are not kept in its
       * mask, and a later query of the action does not show them.
       */

      nxsig_delset(&mask, SIGKILL);
      nxsig_delset(&mask, SIGSTOP);

      for (; ; )
        {
          flags = spin_lock_irqsave(&group->tg_lock);
          sigact = nxsig_find_action_locked(group, signo);
          if (sigact != NULL)
            {
              /* Update the existing sigaction atomically under tg_lock */

              sigact->act.sa_handler = handler;
              sigact->act.sa_mask    = mask;
              sigact->act.sa_flags   = act->sa_flags;
              sigact->act.sa_user    = act->sa_user;
              spin_unlock_irqrestore(&group->tg_lock, flags);
              break;
            }

          if (newact != NULL)
            {
              /* Publish the already-initialized sigaction container */

              sq_addlast((FAR sq_entry_t *)newact, &group->tg_sigactionq);
              newact = NULL;
              spin_unlock_irqrestore(&group->tg_lock, flags);
              break;
            }

          spin_unlock_irqrestore(&group->tg_lock, flags);

          /* Allocate and initialize the new sigaction outside tg_lock */

          newact = nxsig_alloc_action();
          if (newact == NULL)
            {
              return -ENOMEM;
            }

          newact->signo          = (uint8_t)signo;
          newact->act.sa_handler = handler;
          newact->act.sa_mask    = mask;
          newact->act.sa_flags   = act->sa_flags;
          newact->act.sa_user    = act->sa_user;
        }

      if (newact != NULL)
        {
          nxsig_release_action(newact);
        }
    }

  /* A signal that is pending when its action becomes SIG_IGN, or SIG_DFL
   * with a default action that ignores it (SIGCHLD, SIGURG, SIGCONT), is
   * discarded, also when it is blocked (POSIX).
   */

  if (handler == SIG_IGN ||
      (act->sa_handler == SIG_DFL && nxsig_default_ignores(signo)))
    {
      nxsig_discard_pending(group, signo);
    }

#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(CONFIG_SCHED_CHILD_STATUS)
  /* Handle a special case.  Retention of child status is suppressed if
   * signo == SIGCHLD and sa_flags has SA_NOCLDWAIT, or if the action is
   * SIG_IGN (XSI).  Any other action for SIGCHLD retains it again.
   *
   * POSIX.1 leaves it unspecified whether a SIGCHLD signal is generated
   * when a child process terminates.  In NuttX, a SIGCHLD signal is
   * generated in this case; but in some other implementations, it may not
   * be.
   */

  if (signo == SIGCHLD)
    {
      bool nocldwait = (act->sa_flags & SA_NOCLDWAIT) != 0;

#ifdef CONFIG_SIG_DEFAULT
      /* Without CONFIG_SIG_DEFAULT, SIG_IGN is also SIG_DFL */

      if (act->sa_handler == SIG_IGN)
        {
          nocldwait = true;
        }
#endif

      /* We do require a critical section to muck with the TCB values that
       * can be modified by the child thread.
       */

      flags = enter_critical_section();

      if (nocldwait)
        {
          /* Mark that status should be not be retained */

          atomic_or(&group->tg_flags, GROUP_FLAG_NOCLDWAIT);

          /* Free all pending exit status */

          group_remove_children(group);
        }
      else
        {
          atomic_and(&group->tg_flags, ~GROUP_FLAG_NOCLDWAIT);
        }

      leave_critical_section(flags);
    }
#endif

  return OK;
}

int sigaction(int signo, FAR const struct sigaction *act,
              FAR struct sigaction *oact)
{
  int ret;

  /* nxsig_action() does all of the work */

  ret = nxsig_action(signo, act, oact, false);
  if (ret < 0)
    {
      set_errno(-ret);
      return ERROR;
    }

  return OK;
}

/****************************************************************************
 * Name: nxsig_dupactions
 *
 * Description:
 *   Give a new task group (the child of fork() or vfork()) a copy of the
 *   signal actions of the group of its parent: the signal handlers, and
 *   the signals that have the default action.  The signals that the
 *   parent ignores have no action, so the child ignores them too.
 *
 * Input Parameters:
 *   group  - The new task group.  It has no signal actions yet.
 *   parent - The task group of the parent.
 *
 ****************************************************************************/

int nxsig_dupactions(FAR struct task_group_s *group,
                     FAR struct task_group_s *parent)
{
  FAR sigactq_t *sigact;
  FAR sigactq_t *copy;
  irqstate_t flags;
  int i;
  int n;

  /* Copy one action at a time: an allocation cannot be made while the
   * list of the parent is locked, and another thread of the parent can
   * change the list meanwhile.
   */

  for (i = 0; ; i++)
    {
      copy = nxsig_alloc_action();
      if (copy == NULL)
        {
          sq_queue_t list;

          sq_init(&list);
          flags = spin_lock_irqsave(&group->tg_lock);
          sq_move(&group->tg_sigactionq, &list);
          spin_unlock_irqrestore(&group->tg_lock, flags);

          while ((copy = (FAR sigactq_t *)sq_remfirst(&list)) != NULL)
            {
              nxsig_release_action(copy);
            }

          return -ENOMEM;
        }

      flags = spin_lock_irqsave(&parent->tg_lock);
      for (sigact = (FAR sigactq_t *)parent->tg_sigactionq.head, n = 0;
           sigact != NULL && n < i;
           sigact = sigact->flink, n++);

      if (sigact != NULL)
        {
          copy->signo = sigact->signo;
          copy->act   = sigact->act;
        }

      spin_unlock_irqrestore(&parent->tg_lock, flags);

      if (sigact == NULL)
        {
          nxsig_release_action(copy);
          break;
        }

      flags = spin_lock_irqsave(&group->tg_lock);
      sq_addlast((FAR sq_entry_t *)copy, &group->tg_sigactionq);
      spin_unlock_irqrestore(&group->tg_lock, flags);
    }

#ifdef CONFIG_SIG_DEFAULT
  flags = spin_lock_irqsave(&parent->tg_lock);
  group->tg_sigdefault = parent->tg_sigdefault;
  spin_unlock_irqrestore(&parent->tg_lock, flags);
#endif

#if defined(CONFIG_SCHED_HAVE_PARENT) && defined(CONFIG_SCHED_CHILD_STATUS)
  /* SA_NOCLDWAIT (or SIGCHLD set to SIG_IGN) is part of the action of
   * SIGCHLD: the child does not keep the status of its children either.
   */

  flags = enter_critical_section();
  atomic_or(&group->tg_flags,
            atomic_read(&parent->tg_flags) & GROUP_FLAG_NOCLDWAIT);
  leave_critical_section(flags);
#endif

  return OK;
}

/****************************************************************************
 * Name: nxsig_release_action
 *
 * Description:
 *   Deallocate a sigaction Q entry
 *
 ****************************************************************************/

void nxsig_release_action(FAR sigactq_t *sigact)
{
  irqstate_t flags;

  if (CONFIG_SIG_ALLOC_ACTIONS > 1 || is_prealloc_action(sigact))
    {
      /* Non-preallocated instances will never return to heap! */

      flags = spin_lock_irqsave(&g_sigspinlock);
      sq_addlast((FAR sq_entry_t *)sigact, &g_sigfreeaction);
      spin_unlock_irqrestore(&g_sigspinlock, flags);
    }
  else
    {
      kmm_free(sigact);
    }
}
