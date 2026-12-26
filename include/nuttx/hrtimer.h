/****************************************************************************
 * include/nuttx/hrtimer.h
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

#ifndef __INCLUDE_NUTTX_HRTIMER_H
#define __INCLUDE_NUTTX_HRTIMER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/list_type.h>

#include <stdbool.h>
#include <stdint.h>
#include <sys/tree_type.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The maximum delay tick should be INT64_MAX. However, if there are expired
 * hrtimer in the queue, HRTIMER_TIME_BEFORE/AFTER might be incorrect, so we
 * limited the delay to (INT64_MAX >> 1) + 1u, assuming all expired hrtimer
 * can be processed within HRTIMER_MAX_DELAY - 1u.
 */

#define HRTIMER_MAX_DELAY   (((uint64_t)INT64_MAX >> 1) + 1u)

/* Compare functions for the expired time. Since some compilers may not
 * optimize the compare.
 */

#define HRTIMER_TIME_BEFORE(t1, t2)    ((int64_t)((t2) - (t1)) > 0)
#define HRTIMER_TIME_BEFORE_EQ(t1, t2) ((int64_t)((t2) - (t1)) >= 0)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* High-resolution timer modes
 *
 * HRTIMER_MODE_ABS - Absolute expiration time
 * HRTIMER_MODE_REL - Relative timeout from the current time
 */

enum hrtimer_mode_e
{
  HRTIMER_MODE_ABS = 0,  /* Absolute expiration time */
  HRTIMER_MODE_REL       /* Relative delay from now */
};

/* Forward declarations */

struct hrtimer_s;

/* Callback type for high-resolution timer expiration
 *
 * The callback is invoked when the timer expires. It is executed in
 * timer context and must not block.
 */

typedef CODE uint64_t (*hrtimer_entry_t)(FAR const struct hrtimer_s *hrtimer,
                                         uint64_t expired);

#ifdef CONFIG_HRTIMER_TREE
typedef RB_ENTRY(hrtimer_s) hrtimer_node_t; /* RB-Tree node */
#else
typedef struct list_node    hrtimer_node_t; /* List node */
#endif

/* High-resolution timer object
 *
 * The timer is ordered by absolute expiration time and managed by the
 * hrtimer core. The content of this structure should not be accessed
 * directly by users except through the provided APIs.
 */

typedef struct hrtimer_s
{
  hrtimer_node_t  node; /* Node for sorted insertion */
  hrtimer_entry_t func; /* Expiration callback function */
  uint64_t     expired; /* Absolute expiration time (ns) */
} hrtimer_t;

#ifdef CONFIG_HRTIMER_TREE
RB_HEAD(hrtimer_tree_s, hrtimer_s);         /* RB-Tree */
#endif

/* High-resolution timer queue
 *
 * Contains all active high-resolution timers sorted by absolute expiration
 * time, plus the cached earliest timer for O(1) first access.  Each CPU
 * owns a private queue instance.
 *
 * The queue does not embed any lock.  Callers of the queue helpers
 * (hrtimer_queue_insert, hrtimer_queue_remove and hrtimer_queue_first)
 * are responsible for providing their own synchronization (e.g.
 * enter/leave_critical_section).
 */

typedef struct hrtimer_queue_s
{
#ifdef CONFIG_HRTIMER_TREE
  struct hrtimer_tree_s tree; /* RB-tree of active timers */
  hrtimer_t            *head; /* Cached earliest expired node */
#else
  struct list_node      list; /* Sorted list of active timers */
#endif
} hrtimer_queue_t;

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: hrtimer_init
 *
 * Description:
 *   Initialize a high-resolution timer instance.
 *
 * Input Parameters:
 *   hrtimer - Pointer to the hrtimer instance to be initialized
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#define hrtimer_init(hrtimer) memset(hrtimer, 0, sizeof(hrtimer_t))

/****************************************************************************
 * Name: hrtimer_cancel
 *
 * Description:
 *   Cancel a high-resolution timer asynchronously.
 *
 *   If the timer is currently pending, it will be removed from the
 *   hrtimer queue and will not be executed.
 *
 *   If the timer callback is currently executing. This function set the
 *   timer to the cancelled state. The caller will acquire the limited
 *   ownership of the hrtimer, which allow the caller restart the hrtimer,
 *   but the callback function may still be executing on another CPU,
 *   which prevent the caller from freeing the hrtimer.
 *   The caller must call `hrtimer_cancel_sync` to wait for the callback
 *   to be finished. Please use the function with care.
 *   Concurrency errors are prone to occur in this use case.
 *
 *   If the canceled timer was the earliest expired timer in the queue,
 *   the expiration of the underlying hardware timer will be updated to the
 *   expiration time of the next earliest timer
 *
 *   This function is non-blocking and does not wait for a running callback
 *   to finish.
 *
 * Input Parameters:
 *   hrtimer - Pointer to the high-resolution timer instance to cancel.
 *
 * Returned Value:
 *   OK (0) on success; a negated errno value on failure.
 *   > 0 on if the timer callback is running.
 *
 * Assumptions:
 *   - The hrtimer is not NULL.
 *
 ****************************************************************************/

int hrtimer_cancel(FAR hrtimer_t *hrtimer);

/****************************************************************************
 * Name: hrtimer_cancel_sync
 *
 * Description:
 *   Cancel a high-resolution timer and synchronously wait the callback to
 *   be finished.
 *
 *   If the timer callback is running, this function set the timer to the
 *   cancelled state and wait for all all references to be released.
 *   The caller will then acquire full ownership of the hrtimer. After the
 *   function returns, the caller can safely deallocate the hrtimer.
 *   - If sleeping is allowed (normal task context), yields CPU briefly
 *     to avoid busy-waiting.
 *   - Otherwise (interrupt or idle task context), spins until completion.
 *
 * Input Parameters:
 *   hrtimer - Pointer to the high-resolution timer instance to cancel.
 *
 * Returned Value:
 *   OK (0) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int hrtimer_cancel_sync(FAR hrtimer_t *hrtimer);

/****************************************************************************
 * Name: hrtimer_start
 *
 * Description:
 *   Start a high-resolution timer with the specified expiration time.
 *
 *   The expiration time may be specified as either an absolute time or
 *   a relative timeout, depending on the selected mode.
 *
 * Input Parameters:
 *   hrtimer - Pointer to high-resolution timer.
 *   func    - Expiration callback function
 *   expired - Expiration time in nanoseconds
 *   mode    - HRTIMER_MODE_ABS or HRTIMER_MODE_REL
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int hrtimer_start_absolute(FAR hrtimer_t *hrtimer, hrtimer_entry_t func,
                           uint64_t expired);

static inline_function
int hrtimer_start(FAR hrtimer_t *hrtimer, hrtimer_entry_t func,
                  uint64_t expired, enum hrtimer_mode_e mode)
{
  /* In most cases, the mode can be evaluated at compile time.
   * The compiler will optimize the code to avoid the branch.
   */

  uint64_t next_expired;

  if (mode == HRTIMER_MODE_ABS)
    {
      next_expired = expired;
    }
  else
    {
#if !defined(CONFIG_RTC_HIRES) && !defined(CONFIG_ALARM_ARCH) && \
    !defined(CONFIG_TIMER_ARCH) && !defined(CONFIG_SCHED_TICKLESS)
      /* Compensate for unknown phase within the current tick. */

      if (expired > 0)
        {
          expired = expired <= HRTIMER_MAX_DELAY - NSEC_PER_TICK ?
                    expired + NSEC_PER_TICK : HRTIMER_MAX_DELAY;
        }
#endif
      next_expired = clock_systime_nsec() +
                     (expired <= HRTIMER_MAX_DELAY ?
                      expired : HRTIMER_MAX_DELAY);
    }

  return hrtimer_start_absolute(hrtimer, func, next_expired);
}

/****************************************************************************
 * Name: hrtimer_gettime
 *
 * Description:
 *   Get the rest of the delay time of the hrtimer in nanoseconds.
 *
 * Input Parameters:
 *   timer - The hrtimer to be queried.
 *
 * Returned Value
 *   The time until next expiration in nanoseconds.
 *
 * Assumption:
 *   The timer should not be NULL.
 *
 ****************************************************************************/

uint64_t hrtimer_gettime(FAR const hrtimer_t *timer);

/****************************************************************************
 * Name: hrtimer_is_active
 *
 * Description:
 *   Check whether the hrtimer is armed.  The test is defined by the
 *   remaining time reported by hrtimer_gettime(): a non-zero remainder
 *   means the timer is pending and has not expired yet.  A timer whose
 *   expiration time has been reached reports inactive even if it has
 *   not been processed yet, and a zero-delay timer is inactive at the
 *   moment it is queued.
 *
 * Input Parameters:
 *   timer - Pointer to the high-resolution timer instance.
 *
 * Returned Value:
 *   true if the timer is armed and has not expired yet.
 *
 ****************************************************************************/

static inline_function
bool hrtimer_is_active(FAR const hrtimer_t *timer)
{
  /* A non-zero remainder means the timer is pending and has not expired
   * yet.  Evaluate the argument once.
   */

  return hrtimer_gettime(timer) != 0;
}

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_HRTIMER_H */
