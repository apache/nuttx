/****************************************************************************
 * sched/clock/clock.h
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

#ifndef __SCHED_CLOCK_CLOCK_H
#define __SCHED_CLOCK_CLOCK_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/percpu.h>
#include <nuttx/clock.h>
#include <nuttx/compiler.h>
#include <nuttx/spinlock_type.h>

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifndef CONFIG_CLOCK_TIMEKEEPING
DECLARE_PER_CPU_BMP(struct timespec, g_basetime);
DECLARE_PER_CPU_BMP(struct timespec, g_monotonic_basetime);
DECLARE_PER_CPU_BMP(spinlock_t, g_basetime_lock);

#  define g_basetime this_cpu_var_bmp(g_basetime)
#  define g_basetime_lock this_cpu_var_bmp(g_basetime_lock)
#endif

/* The software slew of CLOCK_REALTIME (clock_adjtime.c), under
 * g_basetime_lock
 */

#ifdef CLOCK_ADJTIME_SOFT
extern struct clock_slew_s g_clock_slew;

/* The slew of the past: the sum of the slews up to the start of
 * g_clock_slew.  The slewed time (clock_slewtime_nsec()) is the system time
 * plus all of the slew: it runs at the rate of CLOCK_REALTIME, but a set of
 * CLOCK_REALTIME does not move it.
 */

extern int64_t g_clock_slewsum;
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: clock_basetime
 *
 * Description:
 *   Get the initial time value from the best source available.
 *
 ****************************************************************************/

int  clock_basetime(FAR struct timespec *tp);

/****************************************************************************
 * Name: clock_initialize
 *
 * Description:
 *   Perform one-time initialization of the timing facilities.
 *
 ****************************************************************************/

void clock_initialize(void);

/****************************************************************************
 * Name: clock_update_sched_ticks
 *
 * Description:
 *   Update the scheduler tick counter to a specific value. This function
 *   directly sets the system tick counter to the given value (rather than
 *   incrementing it), typically used for synchronizing or resetting the
 *   scheduler tick count to a known state.
 *
 * Input Parameters:
 *   ticks - The new value to set for the scheduler tick counter
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void clock_update_sched_ticks(clock_t ticks);

/****************************************************************************
 * Name: clock_increase_sched_ticks
 *
 * Description:
 *   Increment the scheduler tick counter. This function should be called
 *   each time the real-time clock interrupt occurs, indicating the passage
 *   of one or more scheduling ticks.
 *
 * Input Parameters:
 *   ticks - The number of ticks to increment (typically 1)
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void clock_increase_sched_ticks(clock_t ticks);

/****************************************************************************
 * Name: clock_get_sched_ticks
 *
 * Description:
 *   Return the current value of the scheduler tick counter. This counter
 *   only increases while the scheduler is running, and is independent of
 *   the real-time clock.
 *
 * Returned Value:
 *   The current number of scheduler ticks.
 *
 ****************************************************************************/

clock_t clock_get_sched_ticks(void);

#ifdef CLOCK_ADJTIME_SOFT
/****************************************************************************
 * Name: clock_slew_realtime
 *
 * Description:
 *   Convert the system time ts into CLOCK_REALTIME: the base time plus the
 *   software slew at that time.  The caller holds g_basetime_lock.
 *
 ****************************************************************************/

void clock_slew_realtime(FAR struct timespec *ts);

/****************************************************************************
 * Name: clock_slew_settime
 *
 * Description:
 *   CLOCK_REALTIME was set (the new base time is in g_basetime): end the
 *   adjtime() slew at the system time now (ns), keep the frequency offset,
 *   and mark the clock not synchronized, as Linux does.  The caller holds
 *   g_basetime_lock.
 *
 ****************************************************************************/

void clock_slew_settime(int64_t now);

/****************************************************************************
 * Name: clock_slewtime_nsec
 *
 * Description:
 *   The slewed time now in ns: the system time plus the software slew of
 *   CLOCK_REALTIME.  It runs at the rate of CLOCK_REALTIME, and a set of
 *   CLOCK_REALTIME does not move it.  Relative waits on CLOCK_REALTIME
 *   count this time.
 *
 ****************************************************************************/

int64_t clock_slewtime_nsec(void);

/****************************************************************************
 * Name: clock_realtime2nsec and clock_slewtime2nsec
 *
 * Description:
 *   The system time in ns at which CLOCK_REALTIME (clock_realtime2nsec())
 *   or the slewed time (clock_slewtime2nsec()) reaches t ns, with the base
 *   time and the slew of now: the exact inverse of the slew.  Not earlier.
 *   0 for a time before the start of the system time.  A later set of
 *   CLOCK_REALTIME or change of the slew can move that time: a wait checks
 *   its clock again when the time comes (wd_start_realtime()).
 *
 ****************************************************************************/

uint64_t clock_realtime2nsec(int64_t t);
uint64_t clock_slewtime2nsec(int64_t t);
#endif

#ifdef CONFIG_SCHED_CPULOAD_SYSCLK

/****************************************************************************
 * Name: cpuload_init
 *
 * Description:
 *   Initialize the CPU load measurement logic.
 *
 ****************************************************************************/

void cpuload_init(void);
#endif

#endif /* __SCHED_CLOCK_CLOCK_H */
