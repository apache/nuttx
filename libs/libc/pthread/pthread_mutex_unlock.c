/****************************************************************************
 * libs/libc/pthread/pthread_mutex_unlock.c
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
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <assert.h>
#include <errno.h>
#include <nuttx/debug.h>

#include <nuttx/pthread.h>

#include "pthread.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_mutex_errcheck
 *
 * Description:
 *   True if an unlock of the mutex by a thread that does not hold it fails
 *   with EPERM.  Error checking is always performed for ERRORCHECK and
 *   RECURSIVE mutex types.  Error checking is only performed for NORMAL
 *   (or DEFAULT) mutex type if the NORMAL mutex is robust.  That is
 *   either:
 *
 *   1. CONFIG_PTHREAD_MUTEX_ROBUST is defined, or
 *   2. CONFIG_PTHREAD_MUTEX_BOTH is defined and the robust flag is set
 *
 ****************************************************************************/

static bool pthread_mutex_errcheck(FAR pthread_mutex_t *mutex)
{
#if defined(CONFIG_PTHREAD_MUTEX_ROBUST)
  UNUSED(mutex);
  return true;
#else
  bool errcheck = false;

#  ifdef CONFIG_PTHREAD_MUTEX_BOTH
  errcheck = (mutex->flags & _PTHREAD_MFLAGS_ROBUST) != 0;
#  endif
#  ifdef CONFIG_PTHREAD_MUTEX_TYPES
  errcheck |= (mutex->type != PTHREAD_MUTEX_NORMAL);
#  endif

  UNUSED(mutex);
  return errcheck;
#endif
}

/****************************************************************************
 * Name: pthread_mutex_release
 *
 * Description:
 *   The unlock of a NORMAL mutex that is not robust by a thread that does
 *   not hold it.  POSIX: undefined.  Here we do the same as glibc: the
 *   mutex is released (the next waiter gets it).  The holder keeps no
 *   count of it: its own unlock later finds the mutex unlocked (EPERM) or
 *   held by another thread (that one is released too, as glibc does).  A
 *   mutex with priority inheritance or protection keeps its holder, whose
 *   priority depends on it: EPERM (the Linux kernel refuses the unlock of
 *   such a futex by another thread too).
 *
 ****************************************************************************/

static int pthread_mutex_release(FAR pthread_mutex_t *mutex)
{
#if defined(CONFIG_PRIORITY_INHERITANCE) || defined(CONFIG_PRIORITY_PROTECT)
#  ifdef CONFIG_PTHREAD_MUTEX_TYPES
  FAR sem_t *sem = &mutex->mutex.mutex.sem;
#  else
  FAR sem_t *sem = &mutex->mutex.sem;
#  endif

  if ((sem->flags & SEM_PRIO_MASK) != SEM_PRIO_NONE)
    {
      return EPERM;
    }
#endif

  /* The holder's count of a recursive mutex goes too (mutex_reset()) */

  mutex_reset(&mutex->mutex);
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pthread_mutex_unlock
 *
 * Description:
 *   The pthread_mutex_unlock() function releases the mutex object referenced
 *   by mutex. The manner in which a mutex is released is dependent upon the
 *   mutex's type attribute. If there are threads blocked on the mutex object
 *   referenced by mutex when pthread_mutex_unlock() is called, resulting in
 *   the mutex becoming available, the scheduling policy is used to determine
 *   which thread shall acquire the mutex. (In the case of
 *   PTHREAD_MUTEX_RECURSIVE mutexes, the mutex becomes available when the
 *   count reaches zero and the calling thread no longer has any locks on
 *   this mutex).
 *
 *   If a signal is delivered to a thread waiting for a mutex, upon return
 *   from the signal handler the thread resumes waiting for the mutex as if
 *   it was not interrupted.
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

int pthread_mutex_unlock(FAR pthread_mutex_t *mutex)
{
  int ret = EPERM;

  sinfo("mutex=%p\n", mutex);
  DEBUGASSERT(mutex != NULL);
  if (mutex == NULL)
    {
      return EINVAL;
    }

  /* The unlock operation is only performed if the mutex is actually locked.
   * EPERM *must* be returned if the mutex type is PTHREAD_MUTEX_ERRORCHECK
   * or PTHREAD_MUTEX_RECURSIVE, or the mutex is a robust mutex, and the
   * current thread does not own the mutex.  Behavior is undefined for the
   * remaining case.
   */

  if (mutex_is_locked(&mutex->mutex))
    {
      if (mutex_is_hold(&mutex->mutex))
        {
#ifndef CONFIG_PTHREAD_MUTEX_UNSAFE
          /* An unlock without pthread_mutex_consistent() makes an
           * inconsistent mutex not recoverable (POSIX).
           */

          if ((mutex->flags & _PTHREAD_MFLAGS_INCONSISTENT) != 0 &&
              !mutex_is_recursive(&mutex->mutex))
            {
              mutex->flags = (mutex->flags & ~_PTHREAD_MFLAGS_INCONSISTENT) |
                             _PTHREAD_MFLAGS_NRECOVERABLE;
            }
#endif

          /* This is either a non-recursive mutex or is the outermost
           * unlock of a recursive mutex.
           */

          ret = pthread_mutex_give(mutex);
        }
      else if (pthread_mutex_errcheck(mutex))
        {
          /* No... return an EPERM error.
           *
           * Per POSIX:  "EPERM should be returned if the mutex type is
           * PTHREAD_MUTEX_ERRORCHECK or PTHREAD_MUTEX_RECURSIVE, or the
           * mutex is a robust mutex, and the current thread does not own
           * the mutex."
           */

          serr("ERROR: Holder=%d returning EPERM\n",
               mutex_get_holder(&mutex->mutex));
          ret = EPERM;
        }
      else
        {
          /* For the case of the non-robust PTHREAD_MUTEX_NORMAL mutex,
           * the behavior is undefined: release it, as glibc does.
           */

          ret = pthread_mutex_release(mutex);
        }
    }

  sinfo("Returning %d\n", ret);
  return ret;
}
