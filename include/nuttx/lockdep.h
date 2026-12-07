/****************************************************************************
 * include/nuttx/lockdep.h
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

#ifndef __INCLUDE_NUTTX_LOCKDEP_H
#define __INCLUDE_NUTTX_LOCKDEP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/queue.h>

#ifdef CONFIG_DEBUG_LOCKDEP

/* The location where a mutex was locked is the backtrace that
 * nxmutex_add_backtrace() stores in mutex_t.
 */

#if CONFIG_LIBC_MUTEX_BACKTRACE < 1
#  error CONFIG_DEBUG_LOCKDEP needs CONFIG_LIBC_MUTEX_BACKTRACE > 0
#endif

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The debug part of mutex_t.  While a thread holds the mutex, node is in
 * the thread's tcb_s::hold_mutex queue and holder is that thread.
 */

struct tcb_s;
struct mutex_s;

typedef struct lockdep_debug_s
{
  dq_entry_t node;                       /* Entry in the holder's queue     */
  FAR struct tcb_s *holder;              /* Queue the node is in, or NULL   */
} lockdep_debug_t;

/* Counters since boot.  Every problem is counted, but only the first
 * CONFIG_DEBUG_LOCKDEP_REPORT_LIMIT of each kind are printed in full, so
 * that a problem on a common path does not flood the syslog.
 */

struct lockdep_stats_s
{
  uint32_t max_depth;                    /* Most mutexes held at once       */
  uint32_t not_held;                     /* Unlocks of mutexes not held     */
  uint32_t exit_held;                    /* Threads that exited holding one */
  uint32_t destroy_held;                 /* Mutexes destroyed while held    */
  uint32_t reinit_held;                  /* Mutexes initialized while held  */
  uint32_t irq_unlock;                   /* Unlocks from interrupt context  */
  uint32_t corrupted;                    /* Inconsistent queues found       */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(CONFIG_BUILD_FLAT) || defined(__KERNEL__)

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: lockdep_get_held
 *
 * Description:
 *   Copy the mutexes held by the calling thread, oldest first.
 *
 * Input Parameters:
 *   held  - Where to copy the mutexes.
 *   nheld - The number of entries that fit in held[].
 *
 * Returned Value:
 *   The number of mutexes held by the calling thread.
 *
 ****************************************************************************/

int lockdep_get_held(FAR const struct mutex_s **held, int nheld);

/****************************************************************************
 * Name: lockdep_get_stats
 *
 * Description:
 *   Return the lockdep counters.
 *
 ****************************************************************************/

void lockdep_get_stats(FAR struct lockdep_stats_s *stats);

/****************************************************************************
 * Name: lockdep_dump
 *
 * Description:
 *   Print the lockdep counters and the calling thread's mutexes to the
 *   syslog.
 *
 ****************************************************************************/

void lockdep_dump(void);

/****************************************************************************
 * Name: lockdep_task_exit
 *
 * Description:
 *   Report a thread that exits while holding mutexes, and unlink them.
 *
 ****************************************************************************/

void lockdep_task_exit(FAR struct tcb_s *tcb);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_BUILD_FLAT || __KERNEL__ */
#else
#  define lockdep_task_exit(tcb)
#endif /* CONFIG_DEBUG_LOCKDEP */
#endif /* __INCLUDE_NUTTX_LOCKDEP_H */
