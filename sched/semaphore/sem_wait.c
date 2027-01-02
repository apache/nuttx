/****************************************************************************
 * sched/semaphore/sem_wait.c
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
#include <nuttx/sched.h>

#include <stdbool.h>
#include <errno.h>
#include <assert.h>
#include <sys/mman.h>

#include <nuttx/init.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/mm/kmap.h>
#include <nuttx/mm/map.h>
#include <nuttx/signal.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"
#include "task/task.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* nxsem_holder_check(): the holder is a thread of another process, and the
 * mutex has no priority inheritance, or it is kernel code that works in the
 * memory of the process.  The caller waits, but the holder gets no holder
 * record.
 */

#define NXSEM_HOLDER_FOREIGN 1

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_shared
 *
 * Description:
 *   Tell if a semaphore in user memory is in a shared mapping (MAP_SHARED)
 *   of the caller: another process can map the same memory.  It takes the
 *   lock of the mappings, so it must not be called in a critical section.
 *
 * Input Parameters:
 *   sem - The semaphore (the address of the caller)
 *
 * Returned Value:
 *   true if the semaphore is in a shared mapping, else false.
 *
 ****************************************************************************/

#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_ARCH_VMA_MAPPING)
bool nxsem_shared(FAR sem_t *sem)
{
  FAR struct mm_map_entry_s *entry;
  bool shared = false;

  if (mm_map_lock() == OK)
    {
      entry = mm_map_find(get_current_mm(), sem, sizeof(*sem));
      shared = entry != NULL && (entry->flags & MAP_SHARED) != 0;
      mm_map_unlock();
    }

  return shared;
}
#endif

/****************************************************************************
 * Name: nxsem_holder_check
 *
 * Description:
 *   Check the holder of a mutex in user memory before the calling thread
 *   gives it a holder record and its priority.  User code can write any
 *   thread ID into the holder word, so the ID can name a thread that the
 *   caller must not change.  The wait fails with EPERM, as FUTEX_LOCK_PI
 *   does on Linux, if the ID names:
 *
 *   - a kernel thread, except as below;
 *   - in a kernel build, a thread of another address environment (another
 *     process; a vfork() child shares the environment of its parent), the
 *     mutex is not in a shared mapping, and the mutex has priority
 *     inheritance.  Only a mutex in a shared mapping can be held by another
 *     process (a process-shared mutex).  Linux tells that from the private
 *     flag of the futex operation.
 *
 *   A mutex without priority inheritance and with such a holder is not an
 *   error: the caller waits, as for a plain futex on Linux.  The copy of a
 *   mutex that the parent held over fork() is an example.  The holder then
 *   gets no record, so the wait changes nothing outside the process of the
 *   caller.
 *
 *   In a kernel build, kernel code can hold a mutex of a process from any
 *   thread: the release of a TCB frees the stack in the heap of its process
 *   (nxsched_release_tcb()).  It selects the address environment of the
 *   process first, so such a holder has the current address environment of
 *   the caller.  The caller waits then too, without a record.
 *
 *   A thread that ends gets no record (nxsem_add_holder_tcb()).
 *
 * Input Parameters:
 *   rtcb   - The TCB of the calling thread
 *   htcb   - The TCB of the thread that the holder word names
 *   sem    - The mutex
 *   shared - True if the mutex is in a shared mapping (nxsem_shared())
 *
 * Returned Value:
 *   OK if the holder can get a holder record, NXSEM_HOLDER_FOREIGN if the
 *   caller waits without a holder record, else -EPERM.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

static inline_function int
nxsem_holder_check(FAR struct tcb_s *rtcb, FAR struct tcb_s *htcb,
                   FAR sem_t *sem, bool shared)
{
  bool kthread = (htcb->flags & TCB_FLAG_TTYPE_MASK) ==
                 TCB_FLAG_TTYPE_KERNEL;

#if defined(CONFIG_BUILD_KERNEL) && defined(CONFIG_ARCH_ADDRENV)
  if (kthread ||
      ((htcb->group != NULL ? htcb->group->tg_addrenv_own : NULL) !=
       (rtcb->group != NULL ? rtcb->group->tg_addrenv_own : NULL) &&
       !shared))
    {
      /* It selected this address environment: it holds the mutex */

      if (htcb->addrenv_curr == rtcb->addrenv_curr)
        {
          return NXSEM_HOLDER_FOREIGN;
        }

      return kthread || (sem->flags & SEM_PRIO_MASK) == SEM_PRIO_INHERIT ?
             -EPERM : NXSEM_HOLDER_FOREIGN;
    }
#endif

  return kthread ? -EPERM : OK;
}

#ifdef CONFIG_PRIORITY_PROTECT
/****************************************************************************
 * Name: nxsem_holder_allowed
 *
 * Description:
 *   Tell if the calling thread may release a holder's PRIO_PROTECT state
 *   or update the holder's ceiling.  This applies the same rule as the
 *   wait path: a kernel semaphore can be held by a kernel thread, while a
 *   mutex in user memory must pass nxsem_holder_check().
 *
 * Input Parameters:
 *   rtcb   - The TCB of the calling thread
 *   htcb   - The TCB of the holder
 *   sem    - The semaphore
 *   shared - True if the semaphore is in a shared mapping
 *
 * Returned Value:
 *   True if the caller may touch the holder, else false.
 *
 * Assumptions:
 *   Called in a critical section.
 *
 ****************************************************************************/

bool nxsem_holder_allowed(FAR struct tcb_s *rtcb,
                          FAR struct tcb_s *htcb,
                          FAR sem_t *sem, bool shared)
{
  return htcb != NULL &&
         (!NXSEM_USER(sem) ||
          nxsem_holder_check(rtcb, htcb, sem, shared) == OK);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_wait_slow
 *
 * Description:
 *   This function attempts to lock the semaphore referenced by 'sem' in
 *   slow mode.
 *
 *   This is an internal OS interface.  It is functionally equivalent to
 *   sem_wait except that:
 *
 *   - It is not a cancellation point, and
 *   - It does not modify the errno value.
 *
 * Input Parameters:
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 *   - EINVAL:  Invalid attempt to get the semaphore
 *   - EINTR:   The wait was interrupted by the receipt of a signal.
 *
 ****************************************************************************/

int nxsem_wait_slow(FAR sem_t *sem)
{
#ifndef CONFIG_DISABLE_ALL_SIGNALS
  sigset_t pendingset;
#endif
  FAR struct tcb_s *rtcb = this_task();
#ifdef CONFIG_MM_KMAP
  FAR sem_t *usem;
#endif
  irqstate_t flags;
  int ret = OK;
  bool unlocked;
  FAR struct tcb_s *htcb = NULL;
  bool mutex = NXSEM_IS_MUTEX(sem);
  bool shared = false;
  bool foreign = false;

  /* A mutex in user memory: is it in a shared mapping?  Here, because the
   * check takes the lock of the mappings.
   */

  if (mutex && NXSEM_USER(sem))
    {
      shared = nxsem_shared(sem);
    }

  /* The following operations must be performed with interrupts
   * disabled because nxsem_post() may be called from an interrupt
   * handler.
   */

  flags = enter_critical_section();

#ifdef CONFIG_ARCH_HAVE_FORK
  /* A semaphore that fork() copied has the waiters of the parent */

  nxsem_drop_copied_waiters(sem);
#endif

  /* Make sure we were supplied with a valid semaphore. */

#ifndef CONFIG_DISABLE_ALL_SIGNALS
  /* A signal can arrive before sem_wait transitions the task to
   * TSTATE_WAIT_SEM. In that window, the wait cannot yet be aborted by
   * sem_wait_irq(). If sem_wait then blocks without re-checking unmasked
   * pending signals, it can sleep indefinitely and miss the interrupt.
   *
   * Not for a mutex or an uninterruptible semaphore: the kernel retries
   * them until it gets the semaphore (mm_lock(), for example).  During a
   * system call an unmasked signal stays pending until the call returns,
   * so the check would make every retry fail at once.
   */

  if (!mutex && (rtcb->flags & TCB_FLAG_UNINTERRUPTIBLE) == 0)
    {
      pendingset = nxsig_pendingset(rtcb);
      nxsig_nandset(&pendingset, &pendingset, &rtcb->sigprocmask);
      if (!sigisemptyset(&pendingset))
        {
          leave_critical_section(flags);
          return -EINTR;
        }
    }
#endif

retry:
#ifdef HAVE_TASK_KCANCEL
  /* A thread that the end of its process canceled in a system call does
   * not start a wait that the cancellation ends (nxnotify_kcancel()).
   */

  if (nxtask_kcanceled(rtcb) &&
      (mutex ? NXSEM_USER(sem) : nxtask_kcancel_wait(rtcb, sem)))
    {
      leave_critical_section(flags);
      return -ECANCELED;
    }
#endif

#ifdef CONFIG_PRIORITY_PROTECT
  /* Check priority ceiling before attempting acquisition or blocking */

  ret = nxsem_protect_check(sem);
  if (ret < 0)
    {
      leave_critical_section(flags);
      return ret;
    }
#endif

  /* Check if the lock is available */

  if (mutex)
    {
      uint32_t mholder;

      /* We lock the mutex for us by setting the blocks bit,
       * this is all that is needed if we block
       */

      mholder = atomic_or(NXSEM_MHOLDER(sem), NXSEM_MBLOCKING_BIT);

      /* Avoid mutex recursion, which is not allowed.  The comparison uses
       * the lock side's encoding so that ids of either sign compare the
       * way they were stored.
       */

      DEBUGASSERT((mholder & (~NXSEM_MBLOCKING_BIT)) !=
                  NXSEM_MAKE_MHOLDER(nxsched_gettid()));

      if (NXSEM_MACQUIRED(mholder))
        {
          /* htcb gets NULL if
           * - the only holder did exit (without posting first)
           * - the mutex was reset before
           * In both cases we simply acquire the mutex, thus recovering
           * from these situations.
           */

          htcb = nxsched_get_tcb(mholder & (~NXSEM_MBLOCKING_BIT));

          /* A mutex in user memory: the holder word can name a thread
           * that the caller must not change.
           */

          if (htcb != NULL && NXSEM_USER(sem))
            {
              ret = nxsem_holder_check(rtcb, htcb, sem, shared);
              if (ret < 0)
                {
                  if ((mholder & NXSEM_MBLOCKING_BIT) == 0)
                    {
                      atomic_and(NXSEM_MHOLDER(sem), ~NXSEM_MBLOCKING_BIT);
                    }

                  leave_critical_section(flags);
                  nxsched_put_tcb(htcb);
                  return ret;
                }

              foreign = ret == NXSEM_HOLDER_FOREIGN;
            }
        }

      unlocked = htcb == NULL;
      if (!unlocked)
        {
          /* This thread blocks: the release of the holder wakes it if the
           * holder ends without an unlock (nxsem_recover_mholder()).
           */

          atomic_or(&htcb->shared_flags, TCB_FLAG_MUTEX_WAITED);

          /* In case of a mutex, store the previous holder in the task's
           * list
           */

          if (mutex && !foreign)
            {
              nxsem_add_holder_tcb(htcb, sem);
            }
        }

      nxsched_put_tcb(htcb);
    }
  else
    {
      unlocked = atomic_sub(NXSEM_COUNT(sem), 1) > 0;
    }

  if (unlocked)
    {
      /* It is, let the task take the semaphore. */

#ifdef CONFIG_PRIORITY_PROTECT
      nxsem_protect_acquire(rtcb, sem);
#endif

      /* For mutexes, we only add the holder to the tasks list at the
       * time when a task blocks on the mutex, for priority restoration
       */

      if (!mutex)
        {
          nxsem_add_holder(sem);
        }
    }

  /* The semaphore is NOT available, We will have to block the
   * current thread of execution.
   */

  else
    {
#ifdef CONFIG_PRIORITY_INHERITANCE
      /* A holder without a record gets no priority (foreign) */

      int prioinherit = foreign ? SEM_PRIO_NONE :
                            sem->flags & SEM_PRIO_MASK;
#endif

      /* First, verify that the task is not already waiting on a
       * semaphore
       */

      DEBUGASSERT(rtcb->waitobj == NULL);

#ifdef HAVE_TASK_KCANCEL
      /* The end of the process ends this wait (nxnotify_kcancel()) */

      if (mutex && NXSEM_USER(sem))
        {
          rtcb->kcancel |= TASK_KCANCEL_UWAIT;
        }
#endif

#ifdef CONFIG_MM_KMAP
      usem = sem;
      sem = kmm_map_user(rtcb, sem, sizeof(*sem));
#endif

      /* Save the waited on semaphore in the TCB.  Save the kind of the wait
       * too: user code can change the type in the semaphore while the
       * thread waits (nxsem_wait_irq()).
       */

      rtcb->waitobj = sem;
      if (mutex)
        {
          rtcb->flags |= TCB_FLAG_MUTEX_WAIT;
        }
      else
        {
          rtcb->flags &= ~TCB_FLAG_MUTEX_WAIT;
        }

      /* If priority inheritance is enabled, then check the priority of
       * the holder of the semaphore.
       */

#ifdef CONFIG_PRIORITY_INHERITANCE
      if (prioinherit == SEM_PRIO_INHERIT)
        {
          /* Disable context switching.  The following operations must be
           * atomic with regard to the scheduler.
           */

          sched_lock();

          /* Boost the priority of any threads holding a count on the
           * semaphore.
           */

          nxsem_boost_priority(sem);
        }
#endif

      /* Set the errno value to zero (preserving the original errno)
       * value).  We reuse the per-thread errno to pass information
       * between sem_waitirq() and this functions.
       */

      rtcb->errcode = OK;

      /* Add the TCB to the prioritized semaphore wait queue, after
       * checking this is not the idle task - descheduling that
       * isn't going to end well.
       */

      DEBUGASSERT(!is_idle_task(rtcb));

      /* Remove the tcb task from the running list. */

      nxsched_remove_self(rtcb);

      /* Add the task to the specified blocked task list */

      rtcb->task_state = TSTATE_WAIT_SEM;
      nxsched_add_prioritized(rtcb, SEM_WAITLIST(sem));

      /* Now, perform the context switch */

      up_switch_context(this_task(), rtcb);

      /* When we resume at this point, either (1) the semaphore has been
       * assigned to this thread of execution, or (2) the semaphore wait
       * has been interrupted by a signal or a timeout.  We can detect
       * these latter cases be examining the per-thread errno value.
       *
       * In the event that the semaphore wait was interrupted by a
       * signal or a timeout, certain semaphore clean-up operations have
       * already been performed (see sem_waitirq.c).  Specifically:
       *
       * - nxsem_canceled() was called to restore the priority of all
       *   threads that hold a reference to the semaphore,
       * - The semaphore count was decremented, and
       * - tcb->waitobj was nullifed.
       *
       * It is necessary to do these things in sem_waitirq.c because a
       * long time may elapse between the time that the signal was issued
       * and this thread is awakened and this leaves a door open to
       * several race conditions.
       */

      /* Check if an error occurred while we were sleeping.  Expected
       * errors include EINTR meaning that we were awakened by a signal
       * or ETIMEDOUT meaning that the timer expired for the case of
       * sem_timedwait().
       *
       * If we were not awakened by a signal or a timeout, then
       * nxsem_add_holder() was called by logic in sem_wait() fore this
       * thread was restarted.
       */

      ret = rtcb->errcode != OK ? -rtcb->errcode : OK;

#ifdef HAVE_TASK_KCANCEL
      rtcb->kcancel &= ~TASK_KCANCEL_UWAIT;
#endif

#ifdef CONFIG_MM_KMAP
      /* Use the address of the caller after the unmap */

      kmm_unmap(sem);
      sem = usem;
#endif

#ifdef CONFIG_PRIORITY_INHERITANCE
      if (prioinherit == SEM_PRIO_INHERIT)
        {
          sched_unlock();
        }
#endif

      /* The holder ended without an unlock while this thread waited
       * (nxsem_recover_mholder()).  Try again to take the mutex over.
       */

      if (ret == -EOWNERDEAD)
        {
          htcb = NULL;
          ret  = OK;
          goto retry;
        }
    }

  /* If this now holds the mutex, set the holder TID and the lock bit */

  if (mutex && ret == OK)
    {
      uint32_t blocking_bit =
        dq_empty(SEM_WAITLIST(sem)) ? 0 : NXSEM_MBLOCKING_BIT;

      atomic_set(NXSEM_MHOLDER(sem), ((uint32_t)rtcb->pid) | blocking_bit);

      /* Other threads wait for this thread (nxsem_recover_mholder()) */

      if (blocking_bit != 0)
        {
          atomic_or(&rtcb->shared_flags, TCB_FLAG_MUTEX_WAITED);
        }
    }

  leave_critical_section(flags);
  return ret;
}
