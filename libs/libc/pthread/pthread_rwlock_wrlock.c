/****************************************************************************
 * libs/libc/pthread/pthread_rwlock_wrlock.c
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
#include <pthread.h>
#include <unistd.h>
#include <errno.h>
#include <nuttx/debug.h>

#include "pthread.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#if CONFIG_TLS_NCLEANUP > 0
static void wrlock_cleanup(FAR void *arg)
{
  FAR struct pthread_rwlock_wr_s *wr = arg;

  pthread_rwlock_wrleave(wr, false);
  pthread_mutex_unlock(&wr->rwlock->lock);
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_rwlock_wrlock
 *
 * Description:
 *   Locks a read/write lock for writing.  A waiting writer gives its
 *   priority: readers of lower or equal priority wait for it.  A thread
 *   that holds the lock for writing gets EDEADLK.
 *
 * Input Parameters:
 *   rw_lock - The read/write lock
 *
 * Returned Value:
 *   0 or an error number
 *
 * Assumptions:
 *
 ****************************************************************************/

int pthread_rwlock_trywrlock(FAR pthread_rwlock_t *rw_lock)
{
  int err;

  if (!PTHREAD_RWLOCK_IS_VALID(rw_lock))
    {
      return EINVAL;
    }

  err = pthread_mutex_trylock(&rw_lock->lock);

  if (err != 0)
    {
      return err;
    }

  if (rw_lock->num_readers > 0 || rw_lock->writer != 0)
    {
      err = EBUSY;
    }
  else
    {
      rw_lock->writer = gettid();
    }

  pthread_mutex_unlock(&rw_lock->lock);
  return err;
}

int pthread_rwlock_clockwrlock(FAR pthread_rwlock_t *rw_lock,
                               clockid_t clockid,
                               FAR const struct timespec *ts)
{
  struct pthread_rwlock_wr_s wr;
  pid_t self = gettid();
  int err;

  if (!PTHREAD_RWLOCK_IS_VALID(rw_lock))
    {
      return EINVAL;
    }

  err = pthread_mutex_lock(&rw_lock->lock);

  if (err != 0)
    {
      return err;
    }

  if (rw_lock->writer == self)
    {
      err = EDEADLK;
      goto exit_with_mutex;
    }

  if (rw_lock->num_readers == 0 && rw_lock->writer == 0)
    {
      rw_lock->writer = self;
      goto exit_with_mutex;
    }

  if (rw_lock->num_writers == UINT16_MAX)
    {
      err = EAGAIN;
      goto exit_with_mutex;
    }

  /* The lock is not free here: the loop below runs at least once and calls
   * pthread_rwlock_wrenter() before it waits.
   */

  wr.rwlock  = rw_lock;
  wr.entered = false;

#if CONFIG_TLS_NCLEANUP > 0
  pthread_cleanup_push(&wrlock_cleanup, &wr);
#endif
  while (rw_lock->writer != 0 || rw_lock->num_readers > 0)
    {
      pthread_rwlock_wrenter(&wr);

      if (ts != NULL)
        {
          err = pthread_cond_clockwait(&rw_lock->cv, &rw_lock->lock,
                                       clockid, ts);
        }
      else
        {
          err = pthread_cond_wait(&rw_lock->cv, &rw_lock->lock);
        }

      if (err != 0)
        {
          break;
        }
    }

#if CONFIG_TLS_NCLEANUP > 0
  pthread_cleanup_pop(0);
#endif

  if (err == 0)
    {
      rw_lock->writer = self;
    }

  pthread_rwlock_wrleave(&wr, err == 0);

exit_with_mutex:
  pthread_mutex_unlock(&rw_lock->lock);
  return err;
}

int pthread_rwlock_timedwrlock(FAR pthread_rwlock_t *rw_lock,
                               FAR const struct timespec *ts)
{
  return pthread_rwlock_clockwrlock(rw_lock, CLOCK_REALTIME, ts);
}

int pthread_rwlock_wrlock(FAR pthread_rwlock_t *rw_lock)
{
  return pthread_rwlock_timedwrlock(rw_lock, NULL);
}
