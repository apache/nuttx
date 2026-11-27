/****************************************************************************
 * libs/libc/pthread/pthread_mutex.c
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
#include <sched.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/irq.h>
#include <nuttx/sched.h>
#include <nuttx/semaphore.h>
#include <nuttx/pthread.h>
#include <nuttx/tls.h>

#include "pthread.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifndef CONFIG_PTHREAD_MUTEX_UNSAFE

/****************************************************************************
 * Name: pthread_mutex_add
 *
 * Description:
 *   Add the mutex to the list of mutexes held by this pthread.
 *
 * Input Parameters:
 *  mutex - The mutex to be locked
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline_function
void pthread_mutex_add(FAR struct pthread_mutex_s *mutex)
{
  FAR struct tls_info_s *tls;

  if ((mutex->flags & _PTHREAD_MFLAGS_ROBUST) != 0)
    {
      tls = tls_get_info();
      DEBUGASSERT(mutex->flink == NULL);

      /* Add the mutex to the list of mutexes held by this pthread */

      mutex->flink = tls->tl_mhead;
      tls->tl_mhead = mutex;
    }
}

/****************************************************************************
 * Name: pthread_mutex_remove
 *
 * Description:
 *   Remove the mutex to the list of mutexes held by this pthread.
 *
 * Input Parameters:
 *  mutex - The mutex to be locked
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static inline_function
void pthread_mutex_remove(FAR struct pthread_mutex_s *mutex)
{
  FAR struct tls_info_s *tls;
  FAR struct pthread_mutex_s *curr;
  FAR struct pthread_mutex_s *prev;

  if ((mutex->flags & _PTHREAD_MFLAGS_ROBUST) != 0)
    {
      tls = tls_get_info();

      /* Remove the mutex from the list of mutexes held by this task */

      for (prev = NULL, curr = tls->tl_mhead;
          curr != NULL && curr != mutex;
          prev = curr, curr = curr->flink)
        {
        }

      DEBUGASSERT(curr == mutex);

      /* Remove the mutex from the list.  prev == NULL means that the mutex
       * to be removed is at the head of the list.
       */

      if (prev == NULL)
        {
          tls->tl_mhead = mutex->flink;
        }
      else
        {
          prev->flink = mutex->flink;
        }

      mutex->flink = NULL;
    }
}

/****************************************************************************
 * Name: pthread_mutex_state
 *
 * Description:
 *   The state of a robust mutex that the caller has just locked.  The
 *   caller keeps an inconsistent mutex and unlocks one that is not
 *   recoverable.
 *
 * Input Parameters:
 *   mutex - The mutex that the caller has locked
 *
 * Returned Value:
 *   0, EOWNERDEAD (locked) or ENOTRECOVERABLE (not locked).
 *
 ****************************************************************************/

static int pthread_mutex_state(FAR struct pthread_mutex_s *mutex)
{
  uint8_t flags = mutex->flags;

  if ((flags & _PTHREAD_MFLAGS_NRECOVERABLE) != 0)
    {
      pthread_mutex_give(mutex);
      return ENOTRECOVERABLE;
    }

  return (flags & _PTHREAD_MFLAGS_INCONSISTENT) != 0 ? EOWNERDEAD : OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_mutex_take
 *
 * Description:
 *   Take the pthread_mutex, waiting if necessary.  If successful, add the
 *   mutex to the list of mutexes held by this thread.
 *
 * Input Parameters:
 *  mutex - The mutex to be locked
 *
 * Returned Value:
 *   0 on success or an errno value on failure.
 *
 ****************************************************************************/

int pthread_mutex_take(FAR struct pthread_mutex_s *mutex,
                       FAR const struct timespec *abs_timeout)
{
  int ret = EINVAL;

  /* Verify input parameters */

  DEBUGASSERT(mutex != NULL);
  if (mutex != NULL)
    {
      /* An inconsistent mutex is locked as any other (EOWNERDEAD) */

      if ((mutex->flags & _PTHREAD_MFLAGS_NRECOVERABLE) != 0)
        {
          ret = ENOTRECOVERABLE;
        }
#ifdef CONFIG_PTHREAD_MUTEX_TYPES
      else if (mutex_is_hold(&mutex->mutex) &&
               mutex->type != PTHREAD_MUTEX_RECURSIVE)
        {
          ret = EDEADLK;
        }
#endif
      else
        {
          /* mutex_clocklock returns zero when successful, and the negative
           * errno value is returned when failed.
           */

          ret = -mutex_clocklock(&mutex->mutex, abs_timeout);

          /* If mutex is recursion, it is already in the linked list,
           * and we should not add it to the link list again.
           */

          if (ret == OK && !mutex_is_recursive(&mutex->mutex))
            {
              pthread_mutex_add(mutex);
              ret = pthread_mutex_state(mutex);
            }
        }
    }

  return ret;
}

/****************************************************************************
 * Name: pthread_mutex_trytake
 *
 * Description:
 *   Try to take the pthread_mutex without waiting.  If successful, add the
 *   mutex to the list of mutexes held by this thread.
 *
 * Input Parameters:
 *  mutex - The mutex to be locked
 *  intr  - false: ignore EINTR errors when locking; true treat EINTR as
 *          other errors by returning the errno value
 *
 * Returned Value:
 *   0 on success or an errno value on failure.
 *
 ****************************************************************************/

int pthread_mutex_trytake(FAR struct pthread_mutex_s *mutex)
{
  int ret = EINVAL;

  /* Verify input parameters */

  DEBUGASSERT(mutex != NULL);
  if (mutex != NULL)
    {
      /* As pthread_mutex_take() */

      if ((mutex->flags & _PTHREAD_MFLAGS_NRECOVERABLE) != 0)
        {
          ret = ENOTRECOVERABLE;
        }
#ifdef CONFIG_PTHREAD_MUTEX_TYPES
      else if (mutex_is_hold(&mutex->mutex) &&
               mutex->type != PTHREAD_MUTEX_RECURSIVE)
        {
          ret = EBUSY;
        }
#endif
      else
        {
          /* Try to take the semaphore underlying the mutex */

          ret = mutex_trylock(&mutex->mutex);
          if (ret < 0)
            {
              ret = -ret;
            }
          else if (!mutex_is_recursive(&mutex->mutex))
            {
              /* If we successfully acquire the mutex, and we didn't get
               * it before, add the mutex to the linked list.
               */

              pthread_mutex_add(mutex);
              ret = pthread_mutex_state(mutex);
            }
        }
    }

  return ret;
}

/****************************************************************************
 * Name: pthread_mutex_give
 *
 * Description:
 *   Take the pthread_mutex and, if successful, add the mutex to the list of
 *   mutexes held by this thread.
 *
 * Input Parameters:
 *  mutex - The mutex to be unlocked
 *
 * Returned Value:
 *   0 on success or an errno value on failure.
 *
 ****************************************************************************/

int pthread_mutex_give(FAR struct pthread_mutex_s *mutex)
{
  int ret = EINVAL;

  /* Verify input parameters */

  DEBUGASSERT(mutex != NULL);
  if (mutex != NULL)
    {
      /* Remove the mutex from the list of mutexes held by this task */

      if (!mutex_is_recursive(&mutex->mutex))
        {
          pthread_mutex_remove(mutex);
        }

      /* Now release the underlying mutex */

      ret = -mutex_unlock(&mutex->mutex);
    }

  return ret;
}

int pthread_mutex_breaklock(FAR struct pthread_mutex_s *mutex,
                            FAR unsigned int *breakval)
{
  int ret = EINVAL;

  /* Verify input parameters */

  DEBUGASSERT(mutex != NULL);
  if (mutex != NULL)
    {
      /* Remove the mutex from the list of mutexes held by this task */

      pthread_mutex_remove(mutex);

      /* Now release the underlying mutex */

      ret = -mutex_breaklock(&mutex->mutex, breakval);
    }

  return ret;
}

FAR sem_t *pthread_mutex_cond_sem(FAR struct pthread_mutex_s *mutex,
                                  FAR unsigned int *breakval)
{
  DEBUGASSERT(mutex != NULL && breakval != NULL);

  pthread_mutex_remove(mutex);

#ifdef CONFIG_PTHREAD_MUTEX_TYPES
  *breakval = mutex->mutex.count;
  mutex->mutex.count = 0;
  return &mutex->mutex.mutex.sem;
#else
  *breakval = 1;
  return &mutex->mutex.sem;
#endif
}

int pthread_mutex_restorelock(FAR struct pthread_mutex_s *mutex,
                              unsigned int breakval)
{
  int ret = EINVAL;

  /* Verify input parameters */

  DEBUGASSERT(mutex != NULL);
  if (mutex != NULL)
    {
      ret = -mutex_restorelock(&mutex->mutex, breakval);
      if (ret == OK)
        {
          /* Add the mutex to the list of mutexes held by this task.  If
           * its holder ended meanwhile, the caller gets EOWNERDEAD.
           */

          pthread_mutex_add(mutex);
          if ((mutex->flags & _PTHREAD_MFLAGS_INCONSISTENT) != 0)
            {
              ret = EOWNERDEAD;
            }
        }
    }

  return ret;
}
#endif
