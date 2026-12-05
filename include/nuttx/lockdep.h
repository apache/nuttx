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

#include <stdint.h>

#ifdef CONFIG_DEBUG_LOCKDEP

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One mutex held by a thread */

struct lockdep_held_s
{
  FAR const void *lock;                  /* The mutex_t                     */
  FAR void       *ip;                    /* Where it was locked             */
};

/* The mutexes held by a thread, in the order they were locked */

struct lockdep_task_s
{
  struct lockdep_held_s held[CONFIG_DEBUG_LOCKDEP_DEPTH];
  uint8_t depth;                         /* Valid entries in held[]         */
  uint8_t lost;                          /* Held but not recorded (full)    */
};

/* Counters since boot */

struct lockdep_stats_s
{
  uint32_t max_depth;                    /* Most mutexes held at once       */
  uint32_t overflow;                     /* Locks not recorded (stack full) */
  uint32_t not_held;                     /* Unlocks of unrecorded mutexes   */
  uint32_t exit_held;                    /* Threads that exited holding one */
  uint32_t destroy_held;                 /* Mutexes destroyed while held    */
};

struct tcb_s;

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
 *   held  - Where to copy the entries.
 *   nheld - The number of entries that fit in held[].
 *
 * Returned Value:
 *   The number of mutexes recorded for the calling thread.
 *
 ****************************************************************************/

int lockdep_get_held(FAR struct lockdep_held_s *held, int nheld);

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
 *   Report a thread that exits while holding mutexes, and forget them.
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
