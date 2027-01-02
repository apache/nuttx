/****************************************************************************
 * libs/libc/pthread/pthread_rwlock.c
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
#include <sched.h>
#include <unistd.h>
#include <errno.h>
#include <nuttx/debug.h>
#include <nuttx/mutex.h>

#include "pthread.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Every waiting writer gave its priority in this round */

#define WR_PRIO_KNOWN(rw) ((rw)->wr_nreg == (rw)->num_writers)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_rwlock_prio
 *
 * Description:
 *   The scheduling priority of the calling thread, 0 if it is not known.
 *
 ****************************************************************************/

static int pthread_rwlock_prio(void)
{
  struct sched_param param;
  int policy;

  if (pthread_getschedparam(pthread_self(), &policy, &param) != 0)
    {
      return 0;
    }

  return param.sched_priority;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_rwlock_rdblocked
 *
 * Description:
 *   Whether a reader must wait.  It must if a writer holds the lock.  With
 *   waiting writers, it must unless its priority is higher than that of
 *   each of them: a writer of higher or equal priority goes first (POSIX,
 *   Thread Execution Scheduling).  While the highest priority of the
 *   waiting writers is not known (a round after the writers of the highest
 *   priority left), the reader waits.
 *
 *   The caller holds rwlock->lock.
 *
 ****************************************************************************/

bool pthread_rwlock_rdblocked(FAR pthread_rwlock_t *rwlock)
{
  if (rwlock->writer != 0)
    {
      return true;
    }

  if (rwlock->num_writers == 0)
    {
      return false;
    }

  return !WR_PRIO_KNOWN(rwlock) ||
         pthread_rwlock_prio() <= rwlock->wr_prio;
}

/****************************************************************************
 * Name: pthread_rwlock_wrenter
 *
 * Description:
 *   A writer starts to wait or waits again.  The first call counts it in
 *   num_writers and reads its priority.  Each writer gives its priority
 *   once in each round: a new round starts when the last writer of the
 *   highest priority leaves, and the others give theirs again when they
 *   wake up.  When the last of them has given it, the readers that may
 *   enter now are woken up.
 *
 *   The caller holds rwlock->lock and has set wr->rwlock, and wr->entered
 *   to false before the first call.
 *
 ****************************************************************************/

void pthread_rwlock_wrenter(FAR struct pthread_rwlock_wr_s *wr)
{
  FAR pthread_rwlock_t *rwlock = wr->rwlock;
  bool again = wr->entered;

  if (!again)
    {
      rwlock->num_writers++;
      wr->prio    = pthread_rwlock_prio();
      wr->entered = true;
    }
  else if (wr->gen == rwlock->wr_gen)
    {
      return;
    }

  wr->gen = rwlock->wr_gen;

  if (rwlock->wr_nreg == 0 || wr->prio > rwlock->wr_prio)
    {
      rwlock->wr_prio = wr->prio;
      rwlock->wr_nmax = 1;
    }
  else if (wr->prio == rwlock->wr_prio)
    {
      rwlock->wr_nmax++;
    }

  rwlock->wr_nreg++;
  if (again && WR_PRIO_KNOWN(rwlock))
    {
      pthread_cond_broadcast(&rwlock->cv);
    }
}

/****************************************************************************
 * Name: pthread_rwlock_wrleave
 *
 * Description:
 *   A writer stops waiting: it took the lock ('took'), its wait ended
 *   with an error, or it was canceled.  It leaves num_writers and its
 *   priority.  When it was the last writer of the highest priority, a new
 *   round starts.  Unless the writer took the lock (its unlock wakes
 *   everyone up), the readers that may enter now and the writers that
 *   must give their priority again are woken up.
 *
 *   The caller holds rwlock->lock and has called pthread_rwlock_wrenter().
 *
 ****************************************************************************/

void pthread_rwlock_wrleave(FAR struct pthread_rwlock_wr_s *wr, bool took)
{
  FAR pthread_rwlock_t *rwlock = wr->rwlock;
  bool round = false;

  rwlock->num_writers--;
  if (wr->gen == rwlock->wr_gen)
    {
      rwlock->wr_nreg--;
      if (wr->prio == rwlock->wr_prio && --rwlock->wr_nmax == 0)
        {
          rwlock->wr_gen++;
          rwlock->wr_nreg = 0;
          rwlock->wr_prio = 0;
          round = true;
        }
    }

  if (!took && (round || rwlock->num_writers == 0))
    {
      pthread_cond_broadcast(&rwlock->cv);
    }
}

int pthread_rwlock_init(FAR pthread_rwlock_t *lock,
                        FAR const pthread_rwlockattr_t *attr)
{
  int err;

  lock->num_readers = 0;
  lock->writer      = 0;
  lock->num_writers = 0;
  lock->wr_nreg     = 0;
  lock->wr_nmax     = 0;
  lock->wr_prio     = 0;
  lock->wr_gen      = 0;

  err = pthread_cond_init(&lock->cv, NULL);
  if (err != 0)
    {
      return err;
    }

  err = pthread_mutex_init(&lock->lock, NULL);
  if (err != 0)
    {
      pthread_cond_destroy(&lock->cv);
      return err;
    }

  /* Count the mutex under our caller, not under pthread_rwlock_init() */

  mutex_stat_site(&lock->lock.mutex, return_address(0));

  return err;
}

int pthread_rwlock_destroy(FAR pthread_rwlock_t *lock)
{
  int cond_err;
  int mutex_err;

  if (!PTHREAD_RWLOCK_IS_VALID(lock))
    {
      return EINVAL;
    }

  cond_err  = pthread_cond_destroy(&lock->cv);
  mutex_err = pthread_mutex_destroy(&lock->lock);

  if (mutex_err)
    {
      return mutex_err;
    }

  return cond_err;
}

int pthread_rwlock_unlock(FAR pthread_rwlock_t *rw_lock)
{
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

  if (rw_lock->writer != 0)
    {
      rw_lock->writer = 0;

      err = pthread_cond_broadcast(&rw_lock->cv);
    }
  else if (rw_lock->num_readers > 0)
    {
      rw_lock->num_readers--;

      if (rw_lock->num_readers == 0)
        {
          err = pthread_cond_broadcast(&rw_lock->cv);
        }
    }
  else
    {
      err = EINVAL;
    }

  pthread_mutex_unlock(&rw_lock->lock);
  return err;
}
