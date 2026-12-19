/****************************************************************************
 * sched/semaphore/sem_clockwait.c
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
#include <unistd.h>
#include <time.h>
#include <assert.h>
#include <errno.h>
#include <sched.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/wdog.h>

#include "sched/sched.h"
#include "clock/clock.h"
#include "semaphore/semaphore.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxsem_clockwait
 *
 * Description:
 *   This function will lock the semaphore referenced by sem as in the
 *   sem_wait() function. However, if the semaphore cannot be locked without
 *   waiting for another process or thread to unlock the semaphore by
 *   performing a sem_post() function, this wait will be terminated when the
 *   specified timeout expires.
 *
 *   The timeout will expire when the absolute time specified by abstime
 *   passes, as measured by the clock on which timeouts are based (that is,
 *   when the value of that clock equals or exceeds abstime), or if the
 *   absolute time specified by abstime has already been passed at the
 *   time of the call.
 *
 *   This is an internal OS interface.  It is functionally equivalent to
 *   sem_wait except that:
 *
 *   - It is not a cancellation point, and
 *   - It does not modify the errno value.
 *
 * Input Parameters:
 *   sem     - Semaphore object
 *   clockid - The timing source to use in the conversion
 *   abstime - The absolute time to wait until a timeout is declared.
 *
 * Returned Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   That may be one of:
 *
 *   EINVAL    The sem argument does not refer to a valid semaphore.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The semaphore could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *   EINTR     A signal interrupted this function.
 *
 ****************************************************************************/

int nxsem_clockwait(FAR sem_t *sem, clockid_t clockid,
                    FAR const struct timespec *abstime)
{
  FAR struct tcb_s *rtcb = this_task();
  irqstate_t flags;
  int ret = -EINVAL;

  DEBUGASSERT(sem != NULL && abstime != NULL);
  DEBUGASSERT(up_interrupt_context() == false);

  /* We will disable interrupts until we have completed the semaphore
   * wait.  We need to do this (as opposed to just disabling pre-emption)
   * because there could be interrupt handlers that are asynchronously
   * posting semaphores and to prevent race conditions with watchdog
   * timeout.  This is not too bad because interrupts will be re-
   * enabled while we are blocked waiting for the semaphore.
   */

  if (clock_timespec_validate(abstime))
    {
      /* Try to take the semaphore without waiting. */

      ret = nxsem_trywait(sem);
      if (ret != OK)
        {
          /* We will have to wait for the semaphore.  Make sure that
           * we were provided with a valid timeout.
           */

          flags = enter_critical_section();

          if (clockid == CLOCK_REALTIME)
            {
              wd_start_realtime(&rtcb->waitdog, abstime,
                                nxsem_timeout, (uintptr_t)rtcb);
            }
          else
            {
              wd_start_abstime(&rtcb->waitdog, abstime,
                               nxsem_timeout, (uintptr_t)rtcb);
            }

          /* Now perform the blocking wait.  If nxsem_wait() fails, the
           * negated errno value will be returned below.
           */

          ret = nxsem_wait(sem);

          leave_critical_section(flags);

          /* Stop the watchdog timer */

          wd_cancel(&rtcb->waitdog);
        }

      /* We can now restore interrupts and delete the watchdog */
    }

  return ret;
}

/****************************************************************************
 * Name: nxsem_cond_wait
 *
 * Description:
 *   Atomically release a mutex semaphore and block on a condition variable
 *   semaphore (optionally with an absolute timeout).  Holding both
 *   sched_lock() and a critical section across the mutex release and wait
 *   entry ensures that no concurrent nxsem_cond_wake() on any CPU can run
 *   between releasing the mutex and queuing the caller on csem->waitlist
 *   (sched_lock() is required because enter_critical_section() alone does
 *   not prevent up_switch_context() inside nxsem_post_slow() when a
 *   higher-priority waiter on msem is unblocked).
 *
 * Input Parameters:
 *   csem    - Condition variable semaphore.
 *   msem    - Mutex semaphore to release before blocking.
 *   clockid - Clock ID when abstime is non-NULL.
 *   abstime - Optional absolute timeout, or NULL for an untimed wait.
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno value on failure.
 *
 ****************************************************************************/

int nxsem_cond_wait(FAR sem_t *csem, FAR sem_t *msem,
                    clockid_t clockid,
                    FAR const struct timespec *abstime)
{
  irqstate_t flags;
  int ret;

  DEBUGASSERT(csem != NULL && msem != NULL);
  DEBUGASSERT(up_interrupt_context() == false);

  sched_lock();
  flags = enter_critical_section();

  ret = nxsem_post(msem);
  if (ret == OK)
    {
      if (abstime != NULL)
        {
          ret = nxsem_clockwait(csem, clockid, abstime);
        }
      else
        {
          ret = nxsem_wait(csem);
        }

      /* POSIX: pthread_cond_wait() and pthread_cond_timedwait() shall not
       * return EINTR.  Convert signal interruption into a spurious wakeup
       * so the caller reacquires the mutex and rechecks its predicate.
       */

      if (ret == -EINTR)
        {
          ret = OK;
        }
    }

  leave_critical_section(flags);
  sched_unlock();

  return ret;
}
