/****************************************************************************
 * include/nuttx/mutex.h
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

#ifndef __INCLUDE_NUTTX_MUTEX_H
#define __INCLUDE_NUTTX_MUTEX_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <assert.h>
#include <stdint.h>

#include <nuttx/lockdep.h>
#include <nuttx/semaphore.h>
#ifdef CONFIG_LOCK_STAT
#  include <nuttx/clock.h>
#  include <nuttx/lock_stat.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define NXMUTEX_INITIALIZER                                             \
  {NXSEM_INITIALIZER(NXSEM_NO_MHOLDER, SEM_TYPE_MUTEX | SEM_PRIO_INHERIT)}

#define NXRMUTEX_INITIALIZER   {NXMUTEX_INITIALIZER, 0}

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* The debug part of mutex_t, like spinlock_debug_t.  It is shared by the
 * lock debug features, each with its own fields.  With none of them the
 * mutex has no debug part.
 */

#if defined(CONFIG_DEBUG_LOCKDEP) || defined(CONFIG_LOCK_STAT)
struct tcb_s;

typedef struct mutex_debug_s
{
#  ifdef CONFIG_DEBUG_LOCKDEP
  /* CONFIG_DEBUG_LOCKDEP.  While a thread holds the mutex, node is in the
   * thread's tcb_s::hold_mutex queue and holder is that thread.
   */

  dq_entry_t node;                       /* Entry in the holder's queue     */
  FAR struct tcb_s *holder;              /* Queue the node is in, or NULL   */
#  endif

#  ifdef CONFIG_LOCK_STAT
  /* CONFIG_LOCK_STAT: table index and the time the mutex was taken */

  struct lock_stat_s stat;
#  endif
} mutex_debug_t;
#endif

struct mutex_s
{
  sem_t sem;
#if CONFIG_LIBC_MUTEX_BACKTRACE > 0
  FAR void *backtrace[CONFIG_LIBC_MUTEX_BACKTRACE];
#endif
#if defined(CONFIG_DEBUG_LOCKDEP) || defined(CONFIG_LOCK_STAT)
  mutex_debug_t debug;
#endif
};

typedef struct mutex_s mutex_t;

struct rmutex_s
{
  mutex_t mutex;
  unsigned int count;
};

typedef struct rmutex_s rmutex_t;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: nxmutex_add_backtrace
 *
 * Description:
 *   This function add the backtrace of the holder of the mutex.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

#if CONFIG_LIBC_MUTEX_BACKTRACE > 0
void nxmutex_add_backtrace(FAR mutex_t *mutex);
#else
#  define nxmutex_add_backtrace(mutex)
#endif

/****************************************************************************
 * Name: lockdep_init, lockdep_acquired, lockdep_release, lockdep_reset,
 *       lockdep_destroy
 *
 * Description:
 *   The lockdep side of the lock debug hooks below (CONFIG_DEBUG_LOCKDEP):
 *   record that the calling thread initialized, locked, unlocked, reset or
 *   destroyed a mutex.  lockdep_acquired() must be called after
 *   nxmutex_add_backtrace(), which records where the mutex was locked.
 *   lockdep_reset() forgets the holder without a report: the lock state was
 *   cleared on purpose, for a robust mutex of a dead thread.  Only kernel
 *   code is tracked; elsewhere lockdep_init() only clears the debug part.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 ****************************************************************************/

#if defined(CONFIG_DEBUG_LOCKDEP) && \
    (defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__))
void lockdep_init(FAR mutex_t *mutex);
void lockdep_acquired(FAR mutex_t *mutex);
void lockdep_release(FAR mutex_t *mutex);
void lockdep_reset(FAR mutex_t *mutex);
void lockdep_destroy(FAR mutex_t *mutex);
#else
#  ifdef CONFIG_DEBUG_LOCKDEP
#    define lockdep_init(mutex) \
       do \
         { \
           (mutex)->debug.node.flink = NULL; \
           (mutex)->debug.node.blink = NULL; \
           (mutex)->debug.holder     = NULL; \
         } \
       while (0)
#  else
#    define lockdep_init(mutex)
#  endif
#  define lockdep_acquired(mutex)
#  define lockdep_release(mutex)
#  define lockdep_reset(mutex)
#  define lockdep_destroy(mutex)
#endif

/****************************************************************************
 * Lock debug hooks
 *
 * Description:
 *   One set of hooks, called by every lock path, for all the lock debug
 *   features.  A feature adds its calls to the macros and functions here,
 *   and its fields to mutex_debug_t.  The hooks are:
 *
 *   nxmutex_stat_var(start), nxmutex_stat_begin(start, mutex)
 *     Before an acquisition that may block: declare the variable 'start'
 *     and set it.  A lock order check (stage 2 of lockdep) is made here,
 *     before the thread waits.  The start time is for
 *     nxmutex_stat_wait() when the lock is taken, and is not used without
 *     CONFIG_LOCK_STAT.
 *   nxmutex_stat_wait(start)
 *     The wait time of the acquisition, 0 if it was not contended.
 *   nxmutex_acquired(mutex, wait)
 *     After every successful lock: lock, trylock, ticklock, clocklock,
 *     timedlock and restorelock.  'wait' is the wait time, 0 if there was
 *     none.  It records the backtrace of the locker and the holder.
 *   nxmutex_released(mutex, ip)
 *     Before every unlock, also from breaklock.  'ip' is the return address
 *     of the caller, for the features that record who unlocked.  It is not
 *     evaluated unless a feature uses it.  A thread that does not hold the
 *     mutex is reported by lockdep; CONFIG_LOCK_STAT counts it here.
 *   nxmutex_debug_init(mutex, site)
 *     In nxmutex_init(), with the address in the caller as 'site'.  The
 *     debug part is cleared since the mutex may be on a stack or in memory
 *     that is not cleared.  'site' groups the mutexes initialized in the
 *     same place; it is not evaluated unless a feature uses it.
 *   nxmutex_stat_site(mutex, site)
 *     For a function that initializes a mutex for its caller, such as
 *     pthread_mutex_init(): count the mutex under 'site', usually its own
 *     return address, instead of the place that called nxmutex_init().
 *   nxmutex_debug_reset(mutex), nxmutex_debug_destroy(mutex)
 *     Before the mutex state is cleared or the mutex is destroyed.  Reset
 *     is the release of a mutex that is not unlocked: a robust mutex of a
 *     dead thread.  Neither reports a non-owner.
 *
 ****************************************************************************/

/* They are macros, not functions, and do not leave a variable behind:
 * code that does nothing would still add code with instrumentation such as
 * gcov, or without optimization.
 *
 * nxmutex_stat_var() declares the variable for the start time and
 * nxmutex_stat_begin() sets it, so the declaration is in a lock function
 * (with no semicolon after either).  Without a feature that times the
 * wait, they and the arguments of the macros below are not expanded.
 */

#ifdef CONFIG_LOCK_STAT
/* nxmutex_stat_begin() gives a non-zero start time only when the mutex is
 * held by another thread, that is when the acquisition will be contended.
 */

#  define nxmutex_stat_var(start) \
     clock_t start;
#  define nxmutex_stat_begin(start, mutex) \
     start = nxmutex_get_holder(mutex) != -1 ? perf_gettime() : 0;
#  define nxmutex_stat_wait(start) \
     ((start) != 0 ? perf_gettime() - (start) : 0)

#  define nxmutex_acquired(mutex, wait) \
     do \
       { \
         nxmutex_add_backtrace(mutex); \
         lockdep_acquired(mutex); \
         lock_stat_acquired(&(mutex)->debug.stat, mutex, \
                            LOCK_STAT_TYPE_MUTEX, wait); \
       } \
     while (0)

#  define nxmutex_released(mutex, ip) \
     do \
       { \
         lockdep_release(mutex); \
         lock_stat_mutex_released(mutex, ip); \
       } \
     while (0)
#else
#  define nxmutex_stat_var(start)
#  define nxmutex_stat_begin(start, mutex)
#  define nxmutex_stat_wait(start) 0

#  define nxmutex_acquired(mutex, wait) \
     do \
       { \
         nxmutex_add_backtrace(mutex); \
         lockdep_acquired(mutex); \
       } \
     while (0)

#  define nxmutex_released(mutex, ip) \
     do \
       { \
         lockdep_release(mutex); \
       } \
     while (0)
#endif

#ifdef CONFIG_LOCK_STAT
#  define nxmutex_debug_init(mutex, site) \
     do \
       { \
         lockdep_init(mutex); \
         lock_stat_init(&(mutex)->debug.stat, LOCK_STAT_TYPE_MUTEX, site); \
       } \
     while (0)
#else
#  define nxmutex_debug_init(mutex, site) lockdep_init(mutex)
#endif

#ifdef CONFIG_LOCK_STAT
#  define nxmutex_stat_site(mutex, site) \
     lock_stat_init(&(mutex)->debug.stat, LOCK_STAT_TYPE_MUTEX, site)
#else
#  define nxmutex_stat_site(mutex, site)
#endif

#define nxmutex_debug_reset(mutex)      lockdep_reset(mutex)
#define nxmutex_debug_destroy(mutex)    lockdep_destroy(mutex)

/****************************************************************************
 * Name: nxmutex_init
 *
 * Description:
 *   This function initializes the UNNAMED mutex. Following a
 *   successful call to nxmutex_init(), the mutex may be used in subsequent
 *   calls to nxmutex_lock(), nxmutex_unlock(), and nxmutex_trylock().  The
 *   mutex remains usable until it is destroyed.
 *
 * Parameters:
 *   mutex - Semaphore to be initialized
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   Zero (OK) is always returned.
 *
 ****************************************************************************/

int nxmutex_init(FAR mutex_t *mutex);

/****************************************************************************
 * Name: nxmutex_is_hold
 *
 * Description:
 *   This function check whether the calling thread hold the mutex
 *   referenced by 'mutex'.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

uint8_t nxmutex_is_hold(FAR mutex_t *mutex);

/****************************************************************************
 * Name: nxmutex_ticklock
 *
 * Description:
 *   This function attempts to lock the mutex referenced by 'mutex'.  If the
 *   mutex value is (<=) zero, then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   mutex   - Mutex object
 *   delay   - Ticks to wait from the start time until the semaphore is
 *             posted.  If ticks is zero, then this function is equivalent
 *             to nxmutex_trylock().
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *
 ****************************************************************************/

int nxmutex_ticklock(FAR mutex_t *mutex, clock_t delay);

/****************************************************************************
 * Name: nxmutex_clocklock
 *
 * Description:
 *   This function attempts to lock the mutex referenced by 'mutex'.  If the
 *   mutex value is (<=) zero, then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   mutex   - Mutex object
 *   clockid - The clock to be used as the time base
 *   abstime - The absolute time when the mutex lock timed out
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *
 ****************************************************************************/

int nxmutex_clocklock(FAR mutex_t *mutex, clockid_t clockid,
                      FAR const struct timespec *abstime);

/****************************************************************************
 * Name: nxmutex_timedlock
 *
 * Description:
 *   This function attempts to lock the mutex .  If the mutex value
 *   is (<=) zero,then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   mutex   - Mutex object
 *   timeout - The time when mutex lock timed out
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *
 ****************************************************************************/

int nxmutex_timedlock(FAR mutex_t *mutex, unsigned int timeout);

/****************************************************************************
 * Name: nrxmutex_lock
 *
 * Description:
 *   This function attempts to lock the recursive mutex referenced by
 *   'rmutex'.The recursive mutex can be locked multiple times in the same
 *   thread.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 ****************************************************************************/

int nxrmutex_lock(FAR rmutex_t *rmutex);

/****************************************************************************
 * Name: nxrmutex_trylock
 *
 * Description:
 *   This function locks the recursive mutex if the recursive mutex is
 *   currently not locked or the same thread call.
 *   If the recursive mutex is locked and other thread call it,
 *   the call returns without blocking.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 *     -EINVAL - Invalid attempt to lock the recursive mutex
 *     -EAGAIN - The recursive mutex is not available.
 *
 ****************************************************************************/

int nxrmutex_trylock(FAR rmutex_t *rmutex);

/****************************************************************************
 * Name: nxrmutex_ticklock
 *
 * Description:
 *   This function attempts to lock the mutex referenced by 'mutex'.  If the
 *   mutex value is (<=) zero, then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   rmutex  - Rmutex object
 *   delay   - Ticks to wait from the start time until the semaphore is
 *             posted.  If ticks is zero, then this function is equivalent
 *             to nxrmutex_trylock().
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *
 ****************************************************************************/

int nxrmutex_ticklock(FAR rmutex_t *rmutex, clock_t delay);

/****************************************************************************
 * Name: nxrmutex_clocklock
 *
 * Description:
 *   This function attempts to lock the mutex referenced by 'mutex'.  If the
 *   mutex value is (<=) zero, then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   rmutex  - Rmutex object
 *   clockid - The clock to be used as the time base
 *   abstime - The absolute time when the mutex lock timed out
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *
 ****************************************************************************/

int nxrmutex_clocklock(FAR rmutex_t *rmutex, clockid_t clockid,
                       FAR const struct timespec *abstime);

/****************************************************************************
 * Name: nxrmutex_timedlock
 *
 * Description:
 *   This function attempts to lock the mutex .  If the mutex value
 *   is (<=) zero,then the calling task will not return until it
 *   successfully acquires the lock or timed out
 *
 * Input Parameters:
 *   rmutex  - Rmutex object
 *   timeout - The time when mutex lock timed out
 *
 * Returned Value:
 *   OK        The mutex successfully acquires
 *   EINVAL    The mutex argument does not refer to a valid mutex.  Or the
 *             thread would have blocked, and the abstime parameter specified
 *             a nanoseconds field value less than zero or greater than or
 *             equal to 1000 million.
 *   ETIMEDOUT The mutex could not be locked before the specified timeout
 *             expired.
 *   EDEADLK   A deadlock condition was detected.
 *   ECANCELED May be returned if the thread is canceled while waiting.
 *
 ****************************************************************************/

int nxrmutex_timedlock(FAR rmutex_t *rmutex, unsigned int timeout);

/****************************************************************************
 * Name: nxrmutex_unlock
 *
 * Description:
 *   This function attempts to unlock the recursive mutex
 *   referenced by 'rmutex'.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 * Assumptions:
 *   This function must not be called from an interrupt handler.
 *   nxsem_post() permits a plain semaphore to be posted from a
 *   handler, but a mutex has an owner, and the post path
 *   asserts against an interrupt-context post.
 *
 ****************************************************************************/

int nxrmutex_unlock(FAR rmutex_t *rmutex);

/****************************************************************************
 * Name: nrxmutex_breaklock
 *
 * Description:
 *   This function attempts to break the recursive mutex
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 ****************************************************************************/

int nxrmutex_breaklock(FAR rmutex_t *rmutex, FAR unsigned int *count);

/****************************************************************************
 * Name: nxrmutex_restorelock
 *
 * Description:
 *   This function attempts to restore the recursive mutex.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 ****************************************************************************/

int nxrmutex_restorelock(FAR rmutex_t *rmutex, unsigned int count);

#define nxrmutex_set_protocol(rmutex, protocol) \
        nxmutex_set_protocol(&(rmutex)->mutex, protocol)
#define nxrmutex_getprioceiling(rmutex, prioceiling) \
        nxmutex_getprioceiling(&(rmutex)->mutex, prioceiling)
#define nxrmutex_setprioceiling(rmutex, prioceiling, old_ceiling) \
        nxmutex_setprioceiling(&(rmutex)->mutex, prioceiling, old_ceiling)

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxmutex_get_holder
 *
 * Description:
 *   This function get the holder of the mutex referenced by 'mutex'.
 *   Note that this is inherently racy unless the calling thread is
 *   holding the mutex.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

static inline_function pid_t nxmutex_get_holder(FAR mutex_t *mutex)
{
  uint32_t mholder = mutex->sem.val.mholder & ~NXSEM_MBLOCKING_BIT;
  return NXSEM_MACQUIRED(mholder) ? (pid_t)mholder : -1;
}

/****************************************************************************
 * Name: nxmutex_is_locked
 *
 * Description:
 *   This function get the lock state the mutex referenced by 'mutex'.
 *   Note that this is inherently racy unless the calling thread is
 *   holding the mutex.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

static inline_function uint8_t nxmutex_is_locked(FAR mutex_t *mutex)
{
  return NXSEM_MACQUIRED(mutex->sem.val.mholder);
}

/****************************************************************************
 * Name: nxmutex_destroy
 *
 * Description:
 *   This function destroys the specified mutex. After a successful call,
 *   the mutex is no longer valid and must not be used in subsequent calls
 *   to nxmutex_lock(), nxmutex_unlock(), or nxmutex_trylock() unless it is
 *   reinitialized with nxmutex_init().
 *
 * Parameters:
 *   mutex - Semaphore to be destroyed
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   Zero (OK) is always returned.
 *
 ****************************************************************************/

static inline_function int nxmutex_destroy(FAR mutex_t *mutex)
{
  nxmutex_debug_destroy(mutex);
  return nxsem_destroy(&mutex->sem);
}

/****************************************************************************
 * Name: nxmutex_lock
 *
 * Description:
 *   This function attempts to lock the mutex referenced by 'mutex'.  The
 *   mutex is implemented with a semaphore, so if the semaphore value is
 *   (<=) zero, then the calling task will not return until it successfully
 *   acquires the lock.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 ****************************************************************************/

static inline_function int nxmutex_lock(FAR mutex_t *mutex)
{
  nxmutex_stat_var(start)
  int ret;

  nxmutex_stat_begin(start, mutex)

  for (; ; )
    {
      /* Take the semaphore (perhaps waiting) */

      ret = nxsem_wait(&mutex->sem);
      if (ret >= 0)
        {
          nxmutex_acquired(mutex, nxmutex_stat_wait(start));
          break;
        }
      else if (ret != -EINTR && ret != -ECANCELED)
        {
          break;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: nxmutex_trylock
 *
 * Description:
 *   This function locks the mutex only if the mutex is currently not locked.
 *   If the mutex has been locked already, the call returns without blocking.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 *     -EINVAL - Invalid attempt to lock the mutex
 *     -EAGAIN - The mutex is not available.
 *
 ****************************************************************************/

static inline_function int nxmutex_trylock(FAR mutex_t *mutex)
{
  int ret;

  ret = nxsem_trywait(&mutex->sem);
  if (ret >= 0)
    {
      nxmutex_acquired(mutex, 0);
    }

  return ret;
}

/****************************************************************************
 * Name: nxmutex_unlock
 *
 * Description:
 *   This function attempts to unlock the mutex referenced by 'mutex'.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 * Assumptions:
 *   This function must not be called from an interrupt handler.
 *   nxsem_post() permits a plain semaphore to be posted from a
 *   handler, but a mutex has an owner, and the post path
 *   asserts against an interrupt-context post.
 *
 ****************************************************************************/

static inline_function int nxmutex_unlock(FAR mutex_t *mutex)
{
  nxmutex_released(mutex, return_address(0));
  return nxsem_post(&mutex->sem);
}

/****************************************************************************
 * Name: nxmutex_reset
 *
 * Description:
 *   This function reset lock state.
 *
 * Parameters:
 *   mutex - mutex descriptor.
 *
 ****************************************************************************/

static inline_function void nxmutex_reset(FAR mutex_t *mutex)
{
  nxmutex_debug_reset(mutex);
  nxsem_reset(&mutex->sem, 1);
}

/****************************************************************************
 * Name: nxmutex_breaklock
 *
 * Description:
 *   This function attempts to break the mutex
 *
 * Parameters:
 *   mutex   - Mutex descriptor.
 *   locked  - Is the mutex break success
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure.
 *   Possible returned errors:
 *
 ****************************************************************************/

static inline_function int nxmutex_breaklock(FAR mutex_t *mutex,
                                             FAR unsigned int *locked)
{
  int ret;

  *locked = 0;
  ret = nxmutex_unlock(mutex);
  if (ret >= 0)
    {
      *locked = 1;
    }

  return ret;
}

/****************************************************************************
 * Name: nxmutex_restorelock
 *
 * Description:
 *   This function attempts to restore the mutex.
 *
 * Parameters:
 *   mutex   - mutex descriptor.
 *   locked  - true: it's mean that the mutex is broke success
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure
 *
 ****************************************************************************/

static inline_function int nxmutex_restorelock(FAR mutex_t *mutex,
                                               unsigned int locked)
{
  return locked ? nxmutex_lock(mutex) : 0;
}

/****************************************************************************
 * Name: nxmutex_set_protocol
 *
 * Description:
 *   This function attempts to set the priority protocol of a mutex.
 *
 * Parameters:
 *   mutex        - mutex descriptor.
 *   protocol     - mutex protocol value to set.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure
 *
 ****************************************************************************/

static inline_function int nxmutex_set_protocol(FAR mutex_t *mutex,
                                                int protocol)
{
  return nxsem_set_protocol(&mutex->sem, protocol);
}

/****************************************************************************
 * Name: nxmutex_getprioceiling
 *
 * Description:
 *   This function attempts to get the priority ceiling of a mutex.
 *
 * Parameters:
 *   mutex        - mutex descriptor.
 *   prioceiling  - location to return the mutex priority ceiling.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure
 *
 ****************************************************************************/

#ifdef CONFIG_PRIORITY_PROTECT
static inline_function int nxmutex_getprioceiling(FAR const mutex_t *mutex,
                                                  FAR int *prioceiling)
{
  return nxsem_getprioceiling(&mutex->sem, prioceiling);
}
#endif

/****************************************************************************
 * Name: nxmutex_setprioceiling
 *
 * Description:
 *   This function attempts to set the priority ceiling of a mutex.
 *
 * Parameters:
 *   mutex        - mutex descriptor.
 *   prioceiling  - mutex priority ceiling value to set.
 *   old_ceiling  - location to return the mutex ceiling priority set before.
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   It follows the NuttX internal error return policy:  Zero (OK) is
 *   returned on success.  A negated errno value is returned on failure
 *
 ****************************************************************************/

#ifdef CONFIG_PRIORITY_PROTECT
static inline_function int nxmutex_setprioceiling(FAR mutex_t *mutex,
                                                  int prioceiling,
                                                  FAR int *old_ceiling)
{
  return nxsem_setprioceiling(&mutex->sem, prioceiling, old_ceiling);
}
#endif

/****************************************************************************
 * Name: nxrmutex_init
 *
 * Description:
 *   This function initializes the UNNAMED recursive mutex. Following a
 *   successful call to nxrmutex_init(), the recursive mutex may be used in
 *   subsequent calls to nxrmutex_lock(), nxrmutex_unlock(),
 *   and nxrmutex_trylock(). The recursive mutex remains usable
 *   until it is destroyed.
 *
 * Parameters:
 *   rmutex - Recursive mutex to be initialized
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   Zero (OK) is always returned.
 *
 ****************************************************************************/

static inline_function int nxrmutex_init(FAR rmutex_t *rmutex)
{
  rmutex->count = 0;
  return nxmutex_init(&rmutex->mutex);
}

/****************************************************************************
 * Name: nxrmutex_destroy
 *
 * Description:
 *   This function destroy the UNNAMED recursive mutex.
 *
 * Parameters:
 *   rmutex - Recursive mutex to be destroyed
 *
 * Return Value:
 *   This is an internal OS interface and should not be used by applications.
 *   Zero (OK) is always returned.
 *
 ****************************************************************************/

static inline_function int nxrmutex_destroy(FAR rmutex_t *rmutex)
{
  int ret = nxmutex_destroy(&rmutex->mutex);

  rmutex->count = 0;
  return ret;
}

/****************************************************************************
 * Name: nxrmutex_is_hold
 *
 * Description:
 *   This function check whether the calling thread hold the recursive mutex
 *   referenced by 'rmutex'.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

static inline_function uint8_t nxrmutex_is_hold(FAR rmutex_t *rmutex)
{
  return nxmutex_is_hold(&rmutex->mutex);
}

/****************************************************************************
 * Name: nxrmutex_is_recursive
 *
 * Description:
 *   This function check whether the recursive mutex is currently held
 *   recursively. That is, whether it's locked more than once by the
 *   current holder.
 *   Note that this is inherently racy unless the calling thread is
 *   holding the mutex.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *  If rmutex has returned to True recursively, otherwise returns false.
 *
 ****************************************************************************/

static inline_function uint8_t nxrmutex_is_recursive(FAR rmutex_t *rmutex)
{
  return rmutex->count > 1;
}

/****************************************************************************
 * Name: nxrmutex_get_holder
 *
 * Description:
 *   This function get the holder of the mutex referenced by 'mutex'.
 *   Note that this is inherently racy unless the calling thread is
 *   holding the mutex.
 *
 * Parameters:
 *   rmutex - Rmutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

static inline_function int nxrmutex_get_holder(FAR rmutex_t *rmutex)
{
  return nxmutex_get_holder(&rmutex->mutex);
}

/****************************************************************************
 * Name: nxrmutex_is_locked
 *
 * Description:
 *   This function get the lock state the recursive mutex
 *   referenced by 'rmutex'.
 *   Note that this is inherently racy unless the calling thread is
 *   holding the mutex.
 *
 * Parameters:
 *   rmutex - Recursive mutex descriptor.
 *
 * Return Value:
 *
 ****************************************************************************/

static inline_function uint8_t nxrmutex_is_locked(FAR rmutex_t *rmutex)
{
  return nxmutex_is_locked(&rmutex->mutex);
}

/****************************************************************************
 * Name: nxrmutex_reset
 *
 * Description:
 *   This function reset lock state.
 *
 * Parameters:
 *   rmutex - rmutex descriptor.
 *
 ****************************************************************************/

static inline_function void nxrmutex_reset(FAR rmutex_t *rmutex)
{
  rmutex->count = 0;
  nxmutex_reset(&rmutex->mutex);
}

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __INCLUDE_NUTTX_MUTEX_H */
