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

#include <stdbool.h>
#include <errno.h>

#include "sched/sched.h"
#include "semaphore/semaphore.h"

#ifdef CONFIG_PRIORITY_PROTECT

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_protect_wait
 *
 * Description:
 *   This function attempts to lock the protected semaphore, set the
 *   holder tcb priority to ceiling priority.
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
 *
 ****************************************************************************/

int nxsem_protect_wait(FAR sem_t *sem)
{
  if ((sem->flags & SEM_PRIO_MASK) == SEM_PRIO_PROTECT)
    {
      FAR struct tcb_s *rtcb = this_task();

      if (rtcb->sched_priority > sem->ceiling)
        {
          return -EINVAL;
        }

      sem->saved = rtcb->sched_priority;
      nxsched_readylist_setprio(rtcb, sem->ceiling);
    }

  return OK;
}

/****************************************************************************
 * Name: nxsem_protect_post
 *
 * Description:
 *   Restore the priority that the holder had before it took the
 *   PTHREAD_PRIO_PROTECT semaphore.  POSIX does not let the thread move
 *   to the tail of the scheduling queue of its priority here.
 *
 *   If the scheduler is locked (as in nxsem_post()), move every ready
 *   task of a higher priority than the saved priority to the pending
 *   list, then write the saved priority back without requeueing the
 *   thread.  The pending tasks run when the scheduler is unlocked.
 *
 *   Otherwise, set the priority to the saved priority plus one first,
 *   then write the saved priority back without requeueing the thread.
 *
 * Input Parameters:
 *   sem - Semaphore descriptor.
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *   sem->saved holds the priority to restore.
 *
 ****************************************************************************/

void nxsem_protect_post(FAR sem_t *sem)
{
  if (sem->saved > 0)
    {
#ifndef CONFIG_SMP
      FAR struct tcb_s *rtcb = this_task();
      FAR struct tcb_s *next;

      if (nxsched_islocked_tcb(rtcb))
        {
          /* No context switch can occur, so the thread stays at the head
           * of the ready-to-run list.  Every ready task above the saved
           * priority must leave the list before the priority goes down,
           * else it stays behind a lower priority thread.
           */

          while ((next = rtcb->flink) != NULL &&
                 next->sched_priority > sem->saved)
            {
              nxsched_remove_readytorun(next);
              nxsched_add_prioritized(next, list_pendingtasks());
              next->task_state = TSTATE_TASK_PENDING;
            }

          /* Restore original priority but keep queue position */

          nxsched_readylist_setprio(rtcb, sem->saved);
          sem->saved = 0;
          return;
        }
#endif

      if (sem->saved < SCHED_PRIORITY_MAX)
        {
          /* Temporary priority boost to trigger scheduler re-evaluation
           * and prevent moving to the tail of the scheduling queue
           */

          nxsched_set_priority(this_task(), sem->saved + 1);

          /* Restore original priority but keep queue position */

          nxsched_readylist_setprio(this_task(), sem->saved);
        }
      else
        {
          /* Already at max priority, just trigger scheduler re-evaluation */

          nxsched_set_priority(this_task(), sem->saved);
        }

      /* Clear saved priority */

      sem->saved = 0;
    }
}

#endif /* CONFIG_PRIORITY_PROTECT */
