/****************************************************************************
 * libs/libc/pthread/pthread_condclockwait.c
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
#include <nuttx/compiler.h>

#include <stdint.h>
#include <unistd.h>
#include <pthread.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/atomic.h>
#include <nuttx/irq.h>
#include <nuttx/wdog.h>
#include <nuttx/signal.h>
#include <nuttx/cancelpt.h>
#include <nuttx/pthread.h>
#include <nuttx/atomic.h>
#include <nuttx/sched.h>

#include "pthread.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_cond_clockwait
 *
 * Description:
 *   A thread can perform a timed wait on a condition variable.
 *
 * Input Parameters:
 *   cond    - the condition variable to wait on
 *   mutex   - the mutex that protects the condition variable
 *   clockid - The timing source to use in the conversion
 *   abstime - wait until this absolute time
 *
 * Returned Value:
 *   OK (0) on success; A non-zero errno value is returned on failure.
 *
 * Assumptions:
 *   Timing is of resolution 1 msec, with +/-1 millisecond accuracy.
 *
 ****************************************************************************/

int pthread_cond_clockwait(FAR pthread_cond_t *cond,
                           FAR pthread_mutex_t *mutex,
                           clockid_t clockid,
                           FAR const struct timespec *abstime)
{
  int ret = OK;
  int status;

  sinfo("cond=%p mutex=%p abstime=%p\n", cond, mutex, abstime);

  /* pthread_cond_clockwait() is a cancellation point */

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

  /* If no wait time is provided, this function degenerates to
   * the same behavior as pthread_cond_wait().
   */

  else if (!abstime)
    {
      ret = pthread_cond_wait(cond, mutex);
    }

  /* When abstime is invalid, then pthread_cond_timedwait fails and
   * returns EINVAL without modifying the state of the condition variable
   * specified by cond or the mutex specified by mutex.
   */

  else if (abstime && !clock_timespec_validate(abstime))
    {
      ret = EINVAL;
    }

  else
    {
      unsigned int nlocks;

      sinfo("Give up mutex...\n");

      sched_lock();

      atomic_add(COND_WAIT_COUNT(cond), 1);

      /* Give up the mutex */

      ret = pthread_mutex_breaklock(mutex, &nlocks);
      if (ret == 0)
        {
          status = nxsem_clockwait_uninterruptible(&cond->sem,
                                                   clockid, abstime);
          if (status < 0)
            {
              ret = -status;
            }
        }

      /* A canceled waiter was not taken off wait_count by a signaler.
       * If a signaler raced with the cancellation, pass its post on to
       * another waiter instead of consuming it.
       */

      if (ret == ECANCELED)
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

      /* Reacquire the mutex (retaining the ret). */

      sinfo("Re-locking...\n");

      status = pthread_mutex_restorelock(mutex, nlocks);

      /* When the wait times out (ETIMEDOUT), we must decrement
       * wait_count to maintain proper accounting.
       */

      if (ret == ETIMEDOUT)
        {
          atomic_sub(COND_WAIT_COUNT(cond), 1);
        }
      else if (ret == 0)
        {
          ret = status;
        }
    }

  leave_cancellation_point();
  sinfo("Returning %d\n", ret);
  return ret;
}
