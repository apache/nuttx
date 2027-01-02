/****************************************************************************
 * libs/libc/pthread/pthread.h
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

#ifndef __INCLUDE_LIBS_LIBC_PTHREAD_H
#define __INCLUDE_LIBS_LIBC_PTHREAD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <pthread.h>
#include <sched.h>
#include <stdbool.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_PTHREAD_MUTEX_TYPES
#  define mutex_init(m)               nxrmutex_init(m)
#  define mutex_destroy(m)            nxrmutex_destroy(m)
#  define mutex_is_hold(m)            nxrmutex_is_hold(m)
#  define mutex_is_locked(m)          nxrmutex_is_locked(m)
#  define mutex_is_recursive(m)       nxrmutex_is_recursive(m)
#  define mutex_get_holder(m)         nxrmutex_get_holder(m)
#  define mutex_reset(m)              nxrmutex_reset(m)
#  define mutex_unlock(m)             nxrmutex_unlock(m)
#  define mutex_lock(m)               nxrmutex_lock(m)
#  define mutex_trylock(m)            nxrmutex_trylock(m)
#  define mutex_breaklock(m,v)        nxrmutex_breaklock(m,v)
#  define mutex_restorelock(m,v)      nxrmutex_restorelock(m,v)
#  define mutex_clocklock(m,t)        nxrmutex_clocklock(m,CLOCK_REALTIME,t)
#  define mutex_set_protocol(m,p)     nxrmutex_set_protocol(m,p)
#  define mutex_getprioceiling(m,p)   nxrmutex_getprioceiling(m,p)
#  define mutex_setprioceiling(m,p,o) nxrmutex_setprioceiling(m,p,o)
#else
#  define mutex_init(m)               nxmutex_init(m)
#  define mutex_destroy(m)            nxmutex_destroy(m)
#  define mutex_is_hold(m)            nxmutex_is_hold(m)
#  define mutex_is_recursive(m)       (false)
#  define mutex_is_locked(m)          nxmutex_is_locked(m)
#  define mutex_get_holder(m)         nxmutex_get_holder(m)
#  define mutex_reset(m)              nxmutex_reset(m)
#  define mutex_unlock(m)             nxmutex_unlock(m)
#  define mutex_lock(m)               nxmutex_lock(m)
#  define mutex_trylock(m)            nxmutex_trylock(m)
#  define mutex_breaklock(m,v)        nxmutex_breaklock(m, v)
#  define mutex_restorelock(m,v)      nxmutex_restorelock(m, v)
#  define mutex_clocklock(m,t)        nxmutex_clocklock(m,CLOCK_REALTIME,t)
#  define mutex_set_protocol(m,p)     nxmutex_set_protocol(m,p)
#  define mutex_getprioceiling(m,p)   nxmutex_getprioceiling(m,p)
#  define mutex_setprioceiling(m,p,o) nxmutex_setprioceiling(m,p,o)
#endif

#define COND_WAIT_COUNT(cond) ((FAR atomic_t *)&(cond)->wait_count)

/* Validate if a pthread_attr_t object is valid.
 *
 * This macro checks:
 * - The attribute pointer is not NULL
 * - The priority field is within valid scheduling priority range
 */

#define PTHREAD_ATTR_IS_VALID(attr) \
  ((attr) != NULL && \
   (attr)->priority >= SCHED_PRIORITY_MIN && \
   (attr)->priority <= SCHED_PRIORITY_MAX)

/* Validate if a sched_param object is valid.
 *
 * This macro checks:
 * - The param pointer is not NULL
 * - The sched_priority field is within valid scheduling priority range
 */

#define SCHED_PARAM_IS_VALID(param) \
  ((param) != NULL && \
   (param)->sched_priority >= SCHED_PRIORITY_MIN && \
   (param)->sched_priority <= SCHED_PRIORITY_MAX)

/* Validate if a pthread_condattr_t object is valid.
 *
 * This macro checks:
 * - The attribute pointer is not NULL
 * - The pshared field contains a valid value
 */

#define PTHREAD_CONDATTR_IS_VALID(attr) \
  ((attr) != NULL && \
   ((attr)->pshared == PTHREAD_PROCESS_PRIVATE || \
    (attr)->pshared == PTHREAD_PROCESS_SHARED))

/* Validate if a pthread_cond_t object is valid.
 *
 * This macro checks:
 * - The condition pointer is not NULL
 * - The clockid field contains a valid value
 */

#define PTHREAD_COND_IS_VALID(cond) \
  ((cond) != NULL && \
   ((cond)->clockid == CLOCK_REALTIME || \
    (cond)->clockid == CLOCK_MONOTONIC))

/* Validate if a pthread_mutexattr_t object is valid.
 *
 * This macro checks:
 * - The attribute pointer is not NULL
 * - The pshared field contains a valid value
 */

#define PTHREAD_MUTEXATTR_IS_VALID(attr) \
  ((attr) != NULL && \
   ((attr)->pshared == PTHREAD_PROCESS_PRIVATE || \
    (attr)->pshared == PTHREAD_PROCESS_SHARED))

/* Validate if a pthread_mutex_t object is valid.
 *
 * This macro checks:
 * - The mutex pointer is not NULL
 * - The underlying semaphore is a mutex,
 *   when initialized, the flag SEM_TYPE_MUTEX is set.
 *   when destroyed, the flag SEM_TYPE_MUTEX is cleared.
 */

#ifdef CONFIG_PTHREAD_MUTEX_TYPES
#  define PTHREAD_MUTEX_IS_VALID(m) \
    ((m) != NULL && \
     ((m)->mutex.mutex.sem.flags & SEM_TYPE_MUTEX))
#else
#  define PTHREAD_MUTEX_IS_VALID(m) \
    ((m) != NULL && \
     ((m)->mutex.sem.flags & SEM_TYPE_MUTEX))
#endif

/* Validate if a pthread_rwlock_t object is valid.
 *
 * This macro checks:
 * - The read-write lock pointer is not NULL
 * - Its condition variable and its mutex are valid.  A zero-filled lock
 *   is not valid, and pthread_rwlock_destroy() makes it not valid.
 */

#define PTHREAD_RWLOCK_IS_VALID(rwlock) \
  ((rwlock) != NULL && \
   PTHREAD_COND_IS_VALID(&(rwlock)->cv) && \
   PTHREAD_MUTEX_IS_VALID(&(rwlock)->lock))

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* A writer that waits for a read-write lock: its priority, the last round
 * of the lock in which it gave it, and whether it is counted in
 * num_writers.
 */

struct pthread_rwlock_wr_s
{
  FAR pthread_rwlock_t *rwlock;
  uint8_t prio;
  uint8_t gen;
  bool entered;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef CONFIG_PTHREAD_MUTEX_UNSAFE
int pthread_mutex_take(FAR struct pthread_mutex_s *mutex,
                       FAR const struct timespec *abs_timeout);
int pthread_mutex_trytake(FAR struct pthread_mutex_s *mutex);
int pthread_mutex_give(FAR struct pthread_mutex_s *mutex);
int pthread_mutex_breaklock(FAR struct pthread_mutex_s *mutex,
                            FAR unsigned int *breakval);
FAR sem_t *pthread_mutex_cond_sem(FAR struct pthread_mutex_s *mutex,
                                  FAR unsigned int *breakval);
int pthread_mutex_restorelock(FAR struct pthread_mutex_s *mutex,
                              unsigned int breakval);
#else
#  define pthread_mutex_take(m,abs_timeout) -mutex_clocklock(&(m)->mutex, \
                                                             abs_timeout)
#  define pthread_mutex_trytake(m)          -mutex_trylock(&(m)->mutex)
#  define pthread_mutex_give(m)             -mutex_unlock(&(m)->mutex)
#  define pthread_mutex_breaklock(m,v)      -mutex_breaklock(&(m)->mutex,v)
#  ifdef CONFIG_PTHREAD_MUTEX_TYPES
#    define pthread_mutex_cond_sem(m,v) \
       (*(v) = (m)->mutex.count, (m)->mutex.count = 0, &(m)->mutex.mutex.sem)
#  else
#    define pthread_mutex_cond_sem(m,v) \
       (*(v) = 1, &(m)->mutex.sem)
#  endif
#  define pthread_mutex_restorelock(m,v)    -mutex_restorelock(&(m)->mutex,v)
#endif

bool pthread_rwlock_rdblocked(FAR pthread_rwlock_t *rwlock);
void pthread_rwlock_wrenter(FAR struct pthread_rwlock_wr_s *wr);
void pthread_rwlock_wrleave(FAR struct pthread_rwlock_wr_s *wr, bool took);

#endif /* __INCLUDE_LIBS_LIBC_PTHREAD_H */