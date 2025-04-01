/****************************************************************************
 * sched/semaphore/sem_forkwaiters.c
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

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/addrenv.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/pgalloc.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_same_object
 *
 * Description:
 *   Check if a thread waits on the memory of a semaphore of the caller.
 *   A shared semaphore can be at another address in each process.
 *
 * Input Parameters:
 *   wtcb - The thread that waits
 *   sem  - The semaphore of the caller
 *
 * Returned Value:
 *   true if wtcb waits on the memory of sem.
 *
 ****************************************************************************/

static bool nxsem_same_object(FAR struct tcb_s *wtcb, FAR sem_t *sem)
{
  FAR struct tcb_s *rtcb = this_task();
  FAR struct addrenv_s *renv = rtcb->group != NULL ?
                              rtcb->group->tg_addrenv_own : NULL;
  FAR struct addrenv_s *wenv = wtcb->group != NULL ?
                              wtcb->group->tg_addrenv_own : NULL;
  uintptr_t page;

  if (renv == NULL || wenv == NULL)
    {
      return false;
    }

  page = up_addrenv_find_page(&renv->addrenv, (uintptr_t)sem);
  if (page == 0)
    {
      return false;
    }

#ifdef CONFIG_MM_KMAP
  /* waitobj is the kernel address that kmm_map_user() gave the waiter: the
   * page pool address of the page.  A semaphore across two pages has a
   * mapping of its own there: keep its waiters.
   */

  if (MM_NPAGES(((uintptr_t)sem & MM_PGMASK) + sizeof(sem_t)) > 1)
    {
      return true;
    }

  return (uintptr_t)wtcb->waitobj ==
         up_addrenv_page_vaddr(page) + ((uintptr_t)sem & MM_PGMASK);
#else
  /* waitobj is the address of the semaphore in the memory of the waiter */

  return up_addrenv_find_page(&wenv->addrenv,
                              (uintptr_t)wtcb->waitobj) == page;
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_drop_copied_waiters
 *
 * Description:
 *   Empty the wait list of a semaphore that fork() copied.  The copy of
 *   a semaphore has the waiters of the parent in its list.  Only the first
 *   waiter is checked: the first wait or post in the child empties a
 *   copied list.
 *
 * Input Parameters:
 *   sem - The semaphore that the caller waits on or posts
 *
 * Returned Value:
 *   true if the wait list was a copy and is now empty.
 *
 * Assumptions:
 *   Called in a critical section, with the address environment of the
 *   caller current.
 *
 ****************************************************************************/

bool nxsem_drop_copied_waiters(FAR sem_t *sem)
{
  FAR struct tcb_s *rtcb = this_task();
  FAR struct tcb_s *wtcb;
  FAR struct addrenv_s *renv = rtcb->group != NULL ?
                              rtcb->group->tg_addrenv_own : NULL;
  int32_t count;

  /* Only a semaphore in user memory has copies.  An interrupt handler and
   * a kernel thread post kernel semaphores only.
   */

  if (up_interrupt_context() || renv == NULL ||
      !up_addrenv_user_vaddr((uintptr_t)sem))
    {
      return false;
    }

  wtcb = (FAR struct tcb_s *)dq_peek(SEM_WAITLIST(sem));
  if (wtcb == NULL)
    {
      return false;
    }

  /* A live waiter in the same address environment (a thread of the same
   * process), or one that waits on the same memory (a shared semaphore),
   * waits on this semaphore.  A waiter without an address environment
   * waits on a kernel semaphore.
   */

  if (g_pidhash[PIDHASH(wtcb->pid)] == wtcb)
    {
      FAR struct addrenv_s *wenv = wtcb->group != NULL ?
                                  wtcb->group->tg_addrenv_own : NULL;

      if (wenv == renv || wenv == NULL)
        {
          return false;
        }

      if (wtcb->task_state == TSTATE_WAIT_SEM &&
          nxsem_same_object(wtcb, sem))
        {
          return false;
        }
    }

  /* The wait list is a copy: no thread waits on this semaphore */

  dq_init(SEM_WAITLIST(sem));

  if (NXSEM_IS_MUTEX(sem))
    {
      atomic_and(NXSEM_MHOLDER(sem), ~NXSEM_MBLOCKING_BIT);
    }
  else
    {
      /* The count was minus the number of the waiters */

      count = atomic_read(NXSEM_COUNT(sem));
      while (count < 0 &&
             !atomic_try_cmpxchg(NXSEM_COUNT(sem), &count, 0))
        {
        }
    }

  return true;
}
