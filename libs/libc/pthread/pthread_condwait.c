/****************************************************************************
 * libs/libc/pthread/pthread_condwait.c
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

#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/atomic.h>
#include <nuttx/cancelpt.h>
#include <nuttx/pthread.h>
#include <nuttx/sched.h>

#include "pthread.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: int pthread_cond_wait
 *
 * Description:
 *   A thread can wait for a condition variable to be signalled or broadcast.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 * Assumptions:
 *
 ****************************************************************************/

int pthread_cond_wait(FAR pthread_cond_t *cond, FAR pthread_mutex_t *mutex)
{
  int status;
  int ret;

  sinfo("cond=%p mutex=%p\n", cond, mutex);

  /* pthread_cond_wait() is a cancellation point */

  enter_cancellation_point();

  /* Make sure that non-NULL references were provided. */

  if (!PTHREAD_COND_IS_VALID(cond) || !PTHREAD_MUTEX_IS_VALID(mutex))
    {
      ret = EINVAL;
    }

  /* Make sure that the caller holds the mutex */

  else if (!mutex_is_hold(&mutex->mutex))
    {
      ret = EPERM;
    }
  else
    {
      unsigned int nlocks;

      /* Give up the mutex */

      sinfo("Give up mutex / take cond\n");

      /* Unlock and block atomically, or a later waiter can steal the post */

      sched_lock();

      atomic_add(COND_WAIT_COUNT(cond), 1);
      ret = pthread_mutex_breaklock(mutex, &nlocks);

      status = -nxsem_wait_uninterruptible(&cond->sem);

      /* A canceled waiter was not taken off wait_count by a signaler.
       * If a signaler raced with the cancellation, pass its post on to
       * another waiter instead of consuming it.
       */

      if (status == ECANCELED)
        {
          if (nxsem_trywait(&cond->sem) < 0)
            {
              atomic_sub(COND_WAIT_COUNT(cond), 1);
            }
          else
            {
              int wcnt = atomic_read(COND_WAIT_COUNT(cond));

              while (wcnt > 0)
                {
                  if (atomic_cmpxchg(COND_WAIT_COUNT(cond), &wcnt, wcnt - 1))
                    {
                      nxsem_post(&cond->sem);
                      break;
                    }
                }
            }
        }

      sched_unlock();

      if (ret == OK)
        {
          /* Report the first failure that occurs */

          ret = status;
        }

      /* Reacquire the mutex.
       *
       * When cancellation points are enabled, we need to hold the mutex
       * when the pthread is canceled and cleanup handlers, if any, are
       * entered.
       */

      sinfo("Reacquire mutex...\n");

      status = pthread_mutex_restorelock(mutex, nlocks);
      if (ret == OK)
        {
          /* Report the first failure that occurs */

          ret = status;
        }
    }

  leave_cancellation_point();
  sinfo("Returning %d\n", ret);
  return ret;
}
