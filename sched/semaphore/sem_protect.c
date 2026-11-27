/****************************************************************************
 * sched/semaphore/sem_protect.c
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

#include <assert.h>
#include <stdbool.h>
#include <errno.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"

#ifdef CONFIG_PRIORITY_PROTECT

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_protect_effective_prio
 *
 * Description:
 *   Compute the effective active priority of a thread as
 *   max(base_priority, inherited priority, ceilings of held PRIO_PROTECT
 *   semaphores).
 *
 * Input Parameters:
 *   tcb - TCB of the thread.
 *
 * Returned Value:
 *   The effective scheduling priority.
 *
 ****************************************************************************/

static int nxsem_protect_effective_prio(FAR struct tcb_s *tcb)
{
  int prio = tcb->base_priority;
  int cmax;

#ifdef CONFIG_PRIORITY_INHERITANCE
  FAR struct semholder_s *pholder;

  if (tcb->boost_priority > prio)
    {
      prio = tcb->boost_priority;
    }

  for (pholder = tcb->holdsem; pholder != NULL; pholder = pholder->tlink)
    {
      FAR struct tcb_s *stcb =
        (FAR struct tcb_s *)dq_peek(SEM_WAITLIST(pholder->sem));

      if (stcb != NULL && stcb->sched_priority > prio)
        {
          prio = stcb->sched_priority;
        }
    }
#endif

  cmax = nxsem_protect_maxceiling(tcb);
  if (cmax > prio)
    {
      prio = cmax;
    }

  return prio;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_protect_maxceiling
 *
 * Description:
 *   Return the highest ceiling among all SEM_PRIO_PROTECT semaphores
 *   currently held by tcb, or 0 if none are held.
 *
 * Input Parameters:
 *   tcb - TCB of the thread.
 *
 * Returned Value:
 *   Maximum held ceiling priority, or 0.
 *
 ****************************************************************************/

int nxsem_protect_maxceiling(FAR struct tcb_s *tcb)
{
  FAR struct addrenv_s *oldenv = NULL;
  bool selected = false;
  uint8_t i;
  int maxc = 0;

  if (tcb->pcount == 0)
    {
      return 0;
    }

  selected = nxsem_waiter_select(tcb, &oldenv);

  for (i = 0; i < tcb->pcount; i++)
    {
      if (tcb->pheld[i]->ceiling > maxc)
        {
          maxc = tcb->pheld[i]->ceiling;
        }
    }

  if (selected)
    {
      nxsem_waiter_restore(this_task(), oldenv);
    }

  return maxc;
}

/****************************************************************************
 * Name: nxsem_protect_check
 *
 * Description:
 *   Verify that the calling thread's current (active) priority does not
 *   exceed the priority ceiling of a SEM_PRIO_PROTECT semaphore.
 *
 * Input Parameters:
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   Zero (OK) if allowed, -EINVAL if the calling thread's active priority
 *   exceeds sem->ceiling, or -EAGAIN if the thread already holds
 *   CONFIG_SEM_PROTECT_MAX_HELD distinct PRIO_PROTECT semaphores.
 *
 ****************************************************************************/

int nxsem_protect_check(FAR sem_t *sem)
{
  if ((sem->flags & SEM_PRIO_MASK) == SEM_PRIO_PROTECT)
    {
      FAR struct tcb_s *rtcb = this_task();

      if (rtcb->sched_priority > sem->ceiling)
        {
          return -EINVAL;
        }

      if (rtcb->pcount >= CONFIG_SEM_PROTECT_MAX_HELD)
        {
          uint8_t i;

          for (i = 0; i < rtcb->pcount; i++)
            {
              if (rtcb->pheld[i] == sem)
                {
                  return OK;
                }
            }

          return -EAGAIN;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: nxsem_protect_acquire
 *
 * Description:
 *   Record sem in tcb's held PRIO_PROTECT array and boost tcb to
 *   max(sched_priority, sem->ceiling).
 *
 * Input Parameters:
 *   tcb - TCB of the thread acquiring the semaphore.
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsem_protect_acquire(FAR struct tcb_s *tcb, FAR sem_t *sem)
{
  if ((sem->flags & SEM_PRIO_MASK) == SEM_PRIO_PROTECT)
    {
      uint8_t i;

      for (i = 0; i < tcb->pcount; i++)
        {
          if (tcb->pheld[i] == sem)
            {
              break;
            }
        }

      if (i == tcb->pcount)
        {
          DEBUGASSERT(tcb->pcount < CONFIG_SEM_PROTECT_MAX_HELD);
          if (tcb->pcount < CONFIG_SEM_PROTECT_MAX_HELD)
            {
              tcb->pheld[tcb->pcount++] = sem;
            }
        }

      if (sem->ceiling > tcb->sched_priority)
        {
          tcb->sched_priority = sem->ceiling;
        }
    }
}

/****************************************************************************
 * Name: nxsem_protect_release
 *
 * Description:
 *   Remove sem from tcb's held PRIO_PROTECT array and recompute tcb's
 *   effective priority from its base priority, any inherited priority, and
 *   the ceilings of any remaining held PRIO_PROTECT semaphores.
 *
 * Input Parameters:
 *   tcb - TCB of the releasing thread.
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsem_protect_release(FAR struct tcb_s *tcb, FAR sem_t *sem)
{
  uint8_t i;
  int new_prio;

  for (i = 0; i < tcb->pcount; i++)
    {
      if (tcb->pheld[i] == sem)
        {
          break;
        }
    }

  if (i == tcb->pcount)
    {
      return;
    }

  tcb->pheld[i] = tcb->pheld[--tcb->pcount];

  new_prio = nxsem_protect_effective_prio(tcb);
  if (tcb->sched_priority != new_prio)
    {
      if (tcb == this_task() && new_prio < SCHED_PRIORITY_MAX)
        {
          /* Temporary priority boost to trigger scheduler re-evaluation
           * and prevent moving to the tail of the scheduling queue
           */

          nxsched_set_priority(tcb, new_prio + 1);

          /* Restore priority while keeping queue position */

          tcb->sched_priority = new_prio;
        }
      else
        {
          nxsched_set_priority(tcb, new_prio);
        }
    }
}

/****************************************************************************
 * Name: nxsem_protect_release_all
 *
 * Description:
 *   Clear all PRIO_PROTECT semaphore records held by a terminating task.
 *
 * Input Parameters:
 *   tcb - TCB of the terminating task.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsem_protect_release_all(FAR struct tcb_s *tcb)
{
  tcb->pcount = 0;
}

/****************************************************************************
 * Name: nxsem_protect_wait
 *
 * Description:
 *   This function attempts to lock the protected semaphore, set the
 *   holder tcb priority to ceiling priority.
 *
 * Input Parameters:
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   Zero (OK) on success or -EINVAL on ceiling violation.
 *
 ****************************************************************************/

int nxsem_protect_wait(FAR sem_t *sem)
{
  int ret = nxsem_protect_check(sem);

  if (ret == OK)
    {
      nxsem_protect_acquire(this_task(), sem);
    }

  return ret;
}

/****************************************************************************
 * Name: nxsem_protect_post
 *
 * Description:
 *   Release sem from the current thread's held PRIO_PROTECT array and
 *   recompute its priority.  Assumes mutex ownership semantics (the holder
 *   releases its own lock; non-holder posts on counting semaphores are not
 *   tracked without growing sem_t).
 *
 * Input Parameters:
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void nxsem_protect_post(FAR sem_t *sem)
{
  nxsem_protect_release(this_task(), sem);
}

#endif /* CONFIG_PRIORITY_PROTECT */
