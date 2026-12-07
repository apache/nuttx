/****************************************************************************
 * include/nuttx/lock_stat.h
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

#ifndef __INCLUDE_NUTTX_LOCK_STAT_H
#define __INCLUDE_NUTTX_LOCK_STAT_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_LOCK_STAT

#include <sys/types.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define LOCK_STAT_TYPE_SPIN   0
#define LOCK_STAT_TYPE_MUTEX  1

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* The part of lock_stat embedded in each lock.  The statistics themselves
 * live in a static table that never points back to the lock, so a lock may
 * be freed, reused or initialized again at any time.  Both fields are only
 * written by the thread that holds or initializes the lock.
 */

struct lock_stat_s
{
  clock_t  hold_start;           /* When the holder took the lock, 0 if none */
  uint16_t index;                /* Table entry, 0 if not assigned yet */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: lock_stat_check_deadlock
 *
 * Description:
 *   Detect and report deadlock chains among mutexes and spinlocks.
 *
 ****************************************************************************/

void lock_stat_check_deadlock(void);

/****************************************************************************
 * Name: lock_stat_init
 *
 * Description:
 *   Assign the table entry for a lock that is being initialized.  All locks
 *   initialized at the same call site 'site' share one entry.
 *
 ****************************************************************************/

void lock_stat_init(FAR struct lock_stat_s *stat, uint8_t type,
                    FAR void *site);

/****************************************************************************
 * Name: lock_stat_spin_init
 *
 * Description:
 *   lock_stat_init() for spin_lock_init(), keyed by the caller.
 *
 ****************************************************************************/

void lock_stat_spin_init(FAR struct lock_stat_s *stat);

/****************************************************************************
 * Name: lock_stat_acquired
 *
 * Description:
 *   Record an acquisition on 'stat'.  'wait' is the wait time (0 if the
 *   lock was uncontended).  A lock that was never initialized through
 *   lock_stat_init() gets its table entry here.
 *
 ****************************************************************************/

void lock_stat_acquired(FAR struct lock_stat_s *stat, FAR void *lock,
                        uint8_t type, clock_t wait);

/****************************************************************************
 * Name: lock_stat_released
 *
 * Description:
 *   Record a release on 'stat' and accumulate the elapsed hold time.
 *
 ****************************************************************************/

void lock_stat_released(FAR struct lock_stat_s *stat);

/****************************************************************************
 * Name: lock_stat_mutex_released
 *
 * Description:
 *   Record the release of a mutex: count it as a non-owner unlock if the
 *   caller does not hold it, then accumulate the hold time.  Called before
 *   the mutex is released.
 *
 ****************************************************************************/

struct mutex_s;
void lock_stat_mutex_released(FAR struct mutex_s *mutex, FAR void *ip);

/****************************************************************************
 * Name: lock_stat_record_violation
 *
 * Description:
 *   Record a non-owner unlock on 'stat'.
 *
 ****************************************************************************/

void lock_stat_record_violation(FAR struct lock_stat_s *stat, FAR void *lock,
                                uint8_t type, FAR void *ip);

/****************************************************************************
 * Name: lock_stat_reset / lock_stat_dump / lock_stat_dump_violations
 ****************************************************************************/

void lock_stat_reset(void);
void lock_stat_dump(int count);
void lock_stat_dump_violations(void);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_LOCK_STAT */
#endif /* __INCLUDE_NUTTX_LOCK_STAT_H */
