/****************************************************************************
 * sched/semaphore/sem_rw.c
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

#include <nuttx/clock.h>
#include <nuttx/rwsem.h>
#include <nuttx/sched.h>
#include <assert.h>
#include <stdbool.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The longest wait of a reader that comes while a writer waits behind
 * readers, so that the readers that hold the lock can leave it.
 * MSEC2TICK() rounds up: at least one tick.
 */

#define RWSEM_DRAIN_TICKS MSEC2TICK(10)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_wait
 *
 * Description:
 *   Wake the waiters that can take the lock now: every waiting reader when
 *   no writer holds the lock, else one waiting writer when nobody holds it.
 *   The other waiters sleep on.  Each post ends the wait of one thread that
 *   counted itself in rwaiter or waiter, and the count goes down at the
 *   post.  So a release wakes only the threads that can go on, and the
 *   posts never exceed the waits.
 *
 *   Readers take the lock whenever no writer holds it, so a thread that
 *   holds it for reading can take it for reading again.  So readers that
 *   come one after the other can keep a writer out.  The lock marks that a
 *   writer waits behind readers (wstarve): a writer that goes to sleep
 *   while readers hold the lock, or that a post woke but found the lock
 *   taken, and a release that wakes readers while writers wait.  While the
 *   mark is set, a reader that comes waits for 10 milliseconds at most
 *   before it takes the lock (down_read()), so the readers drain; and the
 *   next time that nobody holds the lock, a waiting writer goes first and
 *   the lock stays free for the writer that the post wakes (handoff): new
 *   readers and writers wait until a woken writer took it.  Nobody holds
 *   the lock at that time, so no reader waits for itself.
 *
 *   The caller holds rwsem->protected.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

static void up_wait(FAR rw_semaphore_t *rwsem)
{
  if (rwsem->writer > 0 || rwsem->handoff)
    {
      return;
    }

  /* One writer when nobody holds the lock and no reader waits, or when a
   * writer waits behind readers (wstarve)
   */

  if (rwsem->waiter > 0 && rwsem->reader == 0 &&
      (rwsem->wstarve || rwsem->rwaiter == 0))
    {
      int value = 0;

      /* Keep the lock free only for a writer that sleeps on the semaphore
       * now: the post wakes it.
       */

      nxsem_get_value(&rwsem->waiting, &value);
      rwsem->handoff = rwsem->wstarve && value < 0;
      rwsem->wstarve = false;
      rwsem->waiter--;
      nxsem_post(&rwsem->waiting);
      if (rwsem->handoff)
        {
          return;
        }
    }

  /* Every waiting reader when no writer holds the lock, and the lock does
   * not wait for a woken writer
   */

  while (rwsem->rwaiter > 0)
    {
      rwsem->rwaiter--;
      nxsem_post(&rwsem->rwaiting);
      if (rwsem->waiter > 0)
        {
          /* The writers wait behind these readers */

          rwsem->wstarve = true;
        }
    }
}

/****************************************************************************
 * Name: rwsem_sleep
 *
 * Description:
 *   Count the calling thread in *count, and wait on sem without
 *   rwsem->protected until up_wait() posts it.  The caller then checks the
 *   lock again: another thread can take it first.
 *
 *   A signal or the time limit can end the wait without a post.  Then
 *   up_wait() can still count the thread out and post the semaphore before
 *   the thread gets rwsem->protected again: that post stays in the
 *   semaphore.  So the thread takes a post that is in the semaphore, or
 *   else leaves the count.  Then the count and the posts in the semaphore
 *   always add up to the threads in this function.  A post that stayed
 *   would let the next waiter return at once and keep its count: up_wait()
 *   would then count a reader that does not wait, wake it instead of a
 *   waiting writer and leave the lock free while the writer sleeps.
 *
 * Returned Value:
 *   True after a post (also one that it took after the wait ended), false
 *   if a signal or the time limit ended the wait.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor (protected held).
 *   sem    - The semaphore of the readers or of the writers.
 *   count  - The count of the waiting readers or writers.
 *   ticks  - The longest wait in ticks, 0 for no limit.
 *
 ****************************************************************************/

static bool rwsem_sleep(FAR rw_semaphore_t *rwsem, FAR sem_t *sem,
                        FAR int *count, uint32_t ticks)
{
  int ret;

  (*count)++;
  nxmutex_unlock(&rwsem->protected);
  ret = ticks > 0 ? nxsem_tickwait(sem, ticks) : nxsem_wait(sem);
  nxmutex_lock(&rwsem->protected);
  if (ret < 0)
    {
      if (nxsem_trywait(sem) >= 0)
        {
          ret = OK;
        }
      else if (*count > 0)
        {
          (*count)--;
        }
    }

  return ret >= 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: down_read_trylock
 *
 * Description:
 *   Acquire a read lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 * Returned Value:
 *   Return 1 if successful, 0 if failed
 *
 ****************************************************************************/

int down_read_trylock(FAR rw_semaphore_t *rwsem)
{
  int ret = 1;

  nxmutex_lock(&rwsem->protected);

  /* if the write lock is already held by oneself and since the write lock
   * can be recursively held, so, this operation can be converted to a write
   * lock to avoid deadlock.
   */

  if (rwsem->holder == _SCHED_GETTID())
    {
      rwsem->writer++;
    }
  else if (rwsem->writer > 0 || rwsem->handoff)
    {
      ret = 0;
    }
  else
    {
      /* In a scenario where there is no write lock, we just need to
       * make the read base +1.
       */

      rwsem->reader++;
    }

  nxmutex_unlock(&rwsem->protected);
  return ret;
}

/****************************************************************************
 * Name: down_read
 *
 * Description:
 *   Acquire a read lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void down_read(FAR rw_semaphore_t *rwsem)
{
  /* we have to check if there is a write-lock scenario, if there is then we
   * block and wait for the write-lock to be unlocked.
   */

  nxmutex_lock(&rwsem->protected);

  /* if the write lock is already held by oneself and since the write lock
   * can be recursively held, so, this operation can be converted to a write
   * lock to avoid deadlock.
   */

  if (rwsem->holder == _SCHED_GETTID())
    {
      rwsem->writer++;
    }
  else
    {
      bool delayed = false;

      for (; ; )
        {
          uint32_t ticks = 0;

          if (rwsem->writer == 0 && !rwsem->handoff)
            {
              /* A writer waits behind readers: wait for
               * RWSEM_DRAIN_TICKS at most, so that the readers drain.  This
               * thread can hold the lock for reading already: then it goes
               * on after that time.
               */

              if (delayed || !rwsem->wstarve || rwsem->waiter == 0)
                {
                  break;
                }

              ticks = RWSEM_DRAIN_TICKS;
              delayed = true;
            }

          rwsem_sleep(rwsem, &rwsem->rwaiting, &rwsem->rwaiter, ticks);
        }

      /* In a scenario where there is no write lock, we just need to make the
       * read base +1.
       */

      rwsem->reader++;
    }

  nxmutex_unlock(&rwsem->protected);
}

/****************************************************************************
 * Name: up_read
 *
 * Description:
 *   Unlock a read lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void up_read(FAR rw_semaphore_t *rwsem)
{
  nxmutex_lock(&rwsem->protected);

  /* when releasing a read lock and holder is oneself, the read lock is a
   * write lock that has been converted, so it should be released according
   * to the procedures for releasing a write lock.
   */

  if (rwsem->holder == _SCHED_GETTID())
    {
      if (--rwsem->writer <= 0)
        {
          rwsem->holder = RWSEM_NO_HOLDER;
          up_wait(rwsem);
        }
    }
  else
    {
      DEBUGASSERT(rwsem->reader > 0);

      if (--rwsem->reader <= 0)
        {
          up_wait(rwsem);
        }
    }

  nxmutex_unlock(&rwsem->protected);
}

/****************************************************************************
 * Name: down_write_trylock
 *
 * Description:
 *   Acquire a write lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 * Returned Value:
 *   Return 1 if successful, 0 if failed
 *
 ****************************************************************************/

int down_write_trylock(FAR rw_semaphore_t *rwsem)
{
  pid_t tid = _SCHED_GETTID();
  int ret = 1;

  nxmutex_lock(&rwsem->protected);

  if (rwsem->reader > 0 || (rwsem->writer > 0 && tid != rwsem->holder) ||
      (rwsem->writer == 0 && rwsem->handoff))
    {
      nxmutex_unlock(&rwsem->protected);
      ret = 0;
    }
  else
    {
      /* The check passes, then we just need the writer reference + 1 */

      rwsem->writer++;
      rwsem->holder = tid;

      nxmutex_unlock(&rwsem->protected);
    }

  return ret;
}

/****************************************************************************
 * Name: down_write
 *
 * Description:
 *   Acquire a write lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void down_write(FAR rw_semaphore_t *rwsem)
{
  pid_t tid = _SCHED_GETTID();
  bool woken = false;

  nxmutex_lock(&rwsem->protected);

  for (; ; )
    {
      /* The holder takes the lock again */

      if (rwsem->writer > 0 && rwsem->holder == tid)
        {
          break;
        }

      /* A free lock, unless it waits for a woken writer */

      if (rwsem->reader == 0 && rwsem->writer == 0 &&
          (!rwsem->handoff || woken))
        {
          rwsem->handoff = false;
          break;
        }

      /* Readers hold the lock, or another thread was first after a post:
       * the writer waits behind readers.
       */

      if (woken || rwsem->reader > 0)
        {
          rwsem->wstarve = true;
        }

      woken = rwsem_sleep(rwsem, &rwsem->waiting, &rwsem->waiter, 0);
    }

  /* The check passes, then we just need the writer reference + 1 */

  rwsem->writer++;
  rwsem->holder = tid;

  nxmutex_unlock(&rwsem->protected);
}

/****************************************************************************
 * Name: up_write
 *
 * Description:
 *   Unlock a write lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void up_write(FAR rw_semaphore_t *rwsem)
{
  nxmutex_lock(&rwsem->protected);

  DEBUGASSERT(rwsem->writer > 0);
  DEBUGASSERT(rwsem->holder == _SCHED_GETTID());

  if (--rwsem->writer <= 0)
    {
      rwsem->holder = RWSEM_NO_HOLDER;
      up_wait(rwsem);
    }

  nxmutex_unlock(&rwsem->protected);
}

/****************************************************************************
 * Name: downgrade_write
 *
 * Description:
 *   Downgrade write lock to read lock on a read-write-lock object.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void downgrade_write(FAR rw_semaphore_t *rwsem)
{
  nxmutex_lock(&rwsem->protected);

  DEBUGASSERT(rwsem->writer == 1);
  DEBUGASSERT(rwsem->reader == 0);
  DEBUGASSERT(rwsem->holder == _SCHED_GETTID());

  rwsem->writer = 0;
  rwsem->reader++;
  rwsem->holder = RWSEM_NO_HOLDER;

  up_wait(rwsem);
  nxmutex_unlock(&rwsem->protected);
}

/****************************************************************************
 * Name: init_rwsem
 *
 * Description:
 *   Initialize a read-write-lock object, setting its initial state.
 *
 * Input Parameters:
 *   rwsem  - Pointer to the read-write-lock descriptor.
 *
 * Returned Value:
 *   It follows the NuttX internal error return policy: Zero (OK) is
 *   returned on success. A negated errno value is returned on failure.
 *
 ****************************************************************************/

int init_rwsem(FAR rw_semaphore_t *rwsem)
{
  /* Initialize structure information */

  nxmutex_init(&rwsem->protected);
  nxsem_init(&rwsem->waiting, 0, 0);
  nxsem_init(&rwsem->rwaiting, 0, 0);

  rwsem->reader  = 0;
  rwsem->writer  = 0;
  rwsem->waiter  = 0;
  rwsem->rwaiter = 0;
  rwsem->handoff = false;
  rwsem->wstarve = false;
  rwsem->holder = RWSEM_NO_HOLDER;

  return OK;
}

/****************************************************************************
 * Name: destroy_rwsem
 *
 * Description:
 *   Destroy a read-write-lock object, freeing any resources associated with
 *   it.
 *
 * Input Parameters:
 *   rwsem - Pointer to the read-write-lock descriptor.
 *
 ****************************************************************************/

void destroy_rwsem(FAR rw_semaphore_t *rwsem)
{
  /* Need to check if there is still an unlocked or waiting state */

  DEBUGASSERT(rwsem->waiter == 0 && rwsem->rwaiter == 0 &&
              rwsem->reader == 0 && rwsem->writer == 0 &&
              !rwsem->handoff && rwsem->holder == RWSEM_NO_HOLDER);

  nxmutex_destroy(&rwsem->protected);
  nxsem_destroy(&rwsem->waiting);
  nxsem_destroy(&rwsem->rwaiting);
}
