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
#include <sched.h>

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
  int hpriority;

  if (tcb->boost_priority > prio)
    {
      prio = tcb->boost_priority;
    }

  hpriority = nxsem_holder_priority(tcb);
  if (hpriority > prio)
    {
      prio = hpriority;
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
  uint8_t i;
  int maxc = 0;

  for (i = 0; i < tcb->pcount; i++)
    {
      if (tcb->pceil[i] > maxc)
        {
          maxc = tcb->pceil[i];
        }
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
              tcb->pceil[tcb->pcount] = sem->ceiling;
              tcb->pheld[tcb->pcount++] = sem;
            }
        }
      else
        {
          tcb->pceil[i] = sem->ceiling;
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

  tcb->pcount--;
  tcb->pheld[i] = tcb->pheld[tcb->pcount];
  tcb->pceil[i] = tcb->pceil[tcb->pcount];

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
 * Name: nxsem_protect_setprioceiling
 *
 * Description:
 *   Change the ceiling of a SEM_PRIO_PROTECT semaphore and update the
 *   cached ceiling of the holder, if any.
 *
 * Input Parameters:
 *   sem          - Semaphore descriptor.
 *   prioceiling  - New ceiling priority.
 *   old_ceiling  - Location to return the previous ceiling, or NULL.
 *
 * Returned Value:
 *   Zero (OK) on success or -EINVAL if the semaphore is not a
 *   SEM_PRIO_PROTECT semaphore or the ceiling is out of range.
 *
 ****************************************************************************/

int nxsem_protect_setprioceiling(FAR sem_t *sem, int prioceiling,
                                 FAR int *old_ceiling)
{
  FAR struct tcb_s *rtcb;
  FAR struct tcb_s *tcb;
  irqstate_t flags;
  bool shared;
  bool got = false;
  bool allowed = true;
  uint8_t i;
  int new_prio;

  shared = (NXSEM_IS_MUTEX(sem) && NXSEM_USER(sem)) ?
           nxsem_shared(sem) : false;

  flags = enter_critical_section();

  if ((sem->flags & SEM_PRIO_MASK) != SEM_PRIO_PROTECT ||
      prioceiling < SCHED_PRIORITY_MIN ||
      prioceiling > SCHED_PRIORITY_MAX)
    {
      leave_critical_section(flags);
      return -EINVAL;
    }

  if (old_ceiling != NULL)
    {
      *old_ceiling = sem->ceiling;
    }

  sem->ceiling = (uint8_t)prioceiling;

  rtcb = this_task();
  tcb = rtcb;
  if (NXSEM_IS_MUTEX(sem))
    {
      uint32_t mholder = atomic_read(NXSEM_MHOLDER(sem));

      if (NXSEM_MACQUIRED(mholder))
        {
          tcb = nxsched_get_tcb(mholder & (~NXSEM_MBLOCKING_BIT));
          if (tcb != NULL)
            {
              got = true;
              allowed = nxsem_holder_allowed(rtcb, tcb, sem, shared);
            }
          else
            {
              tcb = rtcb;
            }
        }
    }

  if (allowed)
    {
      for (i = 0; i < tcb->pcount; i++)
        {
          if (tcb->pheld[i] == sem)
            {
              tcb->pceil[i] = (uint8_t)prioceiling;
              new_prio = nxsem_protect_effective_prio(tcb);
              if (new_prio > tcb->sched_priority)
                {
                  nxsched_set_priority(tcb, new_prio);
                }
              else if (new_prio < tcb->sched_priority)
                {
                  if (tcb == this_task() && new_prio < SCHED_PRIORITY_MAX)
                    {
                      nxsched_set_priority(tcb, new_prio + 1);
                      tcb->sched_priority = new_prio;
                    }
                  else
                    {
                      nxsched_set_priority(tcb, new_prio);
                    }
                }

              break;
            }
        }
    }

  leave_critical_section(flags);
  if (got)
    {
      nxsched_put_tcb(tcb);
    }

  return OK;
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
